"""(T84)制御サーバーのカメラの確かめ。cam2 の画像を別の糸で読み、(1) 放したあとの 1 枚で「コマが棒に入ったか」(2) 置く間の画像の測り(隙間 g・入口のずれ e・傾き θ)を出す。
周期(server.py の tick)の中では、結果を読む・頼みを置くだけ。画像の読み込み・解析は、ここの糸だけがする。画像が無い・古い(1 秒より前)・読めないときは「判定できない」(unknown)で、腕は止めない。
写した元(判定の中身は同じ。コードの写しで、tools/ は包みに入らないため):
  tools/k3_hover.py  label・opened・find_disc・pitch・find_rod・rod_x・piece_mask・HUE・HUE_E・定数(T75〜T77)
  tools/k3_after.py  choose・analyze(T80。決まりは v2b = 色・塊が無い・高さ|dh|>10 mm・棒が下まで見える rod_gap>10 mm の 4 つ。横 lat は出すだけで決めに使わない。T83 の訂正)
  tools/k3_watch.py  piece_sil と画像ごとの測り(T81)
numpy と Pillow が無い環境では ok = False で、すべて unknown になる。"""
import glob, math, os, threading, time
try:
    import numpy as np
    from PIL import Image
    ok = True
except Exception: np = Image = None; ok = False
STALE = 1.0      # 画像がこれより古い(秒)と判定しない
TOL = dict(dh=10.0, dh_hi2=15.0, gap=10.0)      # v2b の決まり(dh_hi2 = level 2 の上側の許し。下の analyze の注)
GUESS = {-60: (322, 395), 0: (430, 580), 60: (820, 585)}      # 台座の円板の中心の見込み(画素)。2026-12-19 09:27 以降のカメラの位置(1280×720)
DISC_MM, DISC_T, ROD_TOP, ROD_BASE = 80.0, 15.0, 140.0, 15.0      # 円板の径・厚さ、棒の先・根もとの高さ(机から)。so101_gz/print3d/rod_base_flat.scad
OD = {'ring_s': 30.0, 'ring_m': 37.0, 'ring_l': 45.0}      # コマの外径
T = dict(wait=1.5, maxdt=.3, ang=20., zclear=.182, dwin=(75, 55, 45), cwin=(100, 130, 20), wfac=(.9, 1.25), npre=8, nhov=6, rodcon=35, rodcore=120, ztop=12, wtol_px=4.0, minrod=40)
HUE = {'ring_s': ((20, 36), 70, 160), 'ring_m': ((98, 128), 180, 70), 'ring_l': ((-12, 8), 120, 60)}      # 色相(OpenCV の 0〜180)・彩度下限・明るさ下限。detector/real_cam2.py と同じ
def label(m):
    """0/1 の絵の 8 近傍の塊。[(面積, ys, xs)] を面積の大きい順に"""
    h, w = m.shape; seen = np.zeros_like(m, bool); out = []
    for y0, x0 in zip(*np.nonzero(m)):
        if seen[y0, x0]: continue
        st = [(y0, x0)]; seen[y0, x0] = True; P = []
        while st:
            y, x = st.pop(); P.append((y, x))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < h and 0 <= xx < w and m[yy, xx] and not seen[yy, xx]: seen[yy, xx] = True; st.append((yy, xx))
        P = np.array(P); out.append((len(P), P[:, 0], P[:, 1]))
    return sorted(out, key=lambda t: -t[0])
def opened(m):
    """3×3 で縮めてから広げる(1〜2 画素の細かい点を消す)"""
    def sh(a, f):
        p = np.pad(a, 1, constant_values=a.dtype.type(0)); o = None
        for dy in (0, 1, 2):
            for dx in (0, 1, 2):
                s = p[dy:dy + a.shape[0], dx:dx + a.shape[1]]; o = s if o is None else f(o, s)
        return o
    return sh(sh(m, np.minimum), np.maximum)
def find_disc(rgb, g):
    """棒の根もとの円板。(中心 x, 幅, 縦, 下の端 y) か None。白〜薄いベージュ(彩度小・明るい)の最大の塊のうち、見込みに近いもの"""
    x0, x1, y0, y1 = max(g[0] - T['dwin'][0], 0), g[0] + T['dwin'][0], max(g[1] - T['dwin'][1], 0), g[1] + T['dwin'][2]
    a = rgb[y0:y1, x0:x1].astype(int); mx, mn = a.max(2), a.min(2)
    m = opened(((mn > 150) & (mx - mn < 45)).astype(np.uint8))
    best = None
    for n, ys, xs in label(m)[:6]:
        if n < 1500: break
        cx = xs.mean() + x0; cy = ys.mean() + y0
        if abs(cx - g[0]) > 60 or abs(cy - g[1]) > 50: continue
        best = (n, ys, xs); break
    if best is None: return None
    n, ys, xs = best; w = 0; row = {}
    for y, x in zip(ys, xs): row.setdefault(y, []).append(x)
    ww = {y: max(v) - min(v) + 1 for y, v in row.items()}; w = float(np.percentile(list(ww.values()), 98)); wr = max(ww, key=ww.get)
    cx = float(np.mean([(min(v) + max(v)) / 2 for y, v in row.items() if ww[y] >= .9 * w])) + x0
    return dict(cx=cx, w=w, h=float(ys.max() - ys.min() + 1), fy=float(ys.max() + y0), ty=float(ys.min() + y0))
def pitch(w, h):
    """円板の縦 h と幅 w から見下ろす角 φ[rad]。h / w = sin φ + (15/80) cos φ(上面の楕円 + 厚さ)"""
    r = h / w; k = DISC_T / DISC_MM; v = r / math.sqrt(1 + k * k)
    if not 0 < v < 1: return None
    return math.asin(v) - math.atan(k)
def find_rod(rgb, d, minrod=None):
    """棒の筋を探して直線を当てはめる。dict(a, b, y0, ytop, ybot, n, rms) か None。x = a + b(y − y0)
    行ごとに「明るくて色が薄く、両側(9〜14 画素外)より 35 以上明るい」所のうち、いちばん差の大きい 1 つを筋の候補にする。
    そのあと、傾きが ±0.25 以内の直線を RANSAC(2 画素以内の点が最も多い直線)で当てはめ、内側の点で最小二乗にする"""
    mr = minrod or T['minrod']; cx = d['cx']; x0, x1 = max(int(cx - 70), 0), int(cx + 70); y0, y1 = max(int(d['ty'] - 190), 0), int(d['ty'] + 8); a = rgb[y0:y1, x0:x1].astype(float)      # 窓が画像の外へ出ても、負の添字で別の所を読まない(T77 で直した。左の台座で棒が見つからなかった原因の 1 つ)
    mx, mn = a.max(2), a.min(2); br = a.mean(2); n = br.shape[1]; cs = np.concatenate([np.zeros((br.shape[0], 1)), np.cumsum(br, 1)], 1)
    box = lambda lo, hi: (cs[:, hi] - cs[:, lo]) / (hi - lo)
    c = np.arange(14, n - 14); core = np.stack([box(i - 1, i + 2) for i in c], 1); bl = np.stack([box(i - 14, i - 8) for i in c], 1); bgr = np.stack([box(i + 9, i + 15) for i in c], 1)
    sat = (mx - mn)[:, 14:n - 14] < 45; con = np.minimum(core - bl, core - bgr); con = np.where(sat & (core > T['rodcore']), con, -1)
    k = con.argmax(1); best = con[np.arange(len(k)), k]; pts = []
    for i in np.nonzero(best > T['rodcon'])[0]:
        cc = k[i] + 14; seg = br[i, cc - 3:cc + 4] - min(bl[i, k[i]], bgr[i, k[i]]); seg = np.clip(seg, 0, None); pts.append((i + y0, float((np.arange(cc - 3, cc + 4) * seg).sum() / seg.sum()) + x0))
    if len(pts) < mr: return None
    P = np.array(pts); rng = np.random.default_rng(0); bi = None
    for _ in range(300):
        i, j = rng.choice(len(P), 2, replace=False)
        if abs(P[i, 0] - P[j, 0]) < min(30, .5 * mr): continue
        b = (P[j, 1] - P[i, 1]) / (P[j, 0] - P[i, 0])
        if abs(b) > .25: continue
        inl = np.abs(P[:, 1] - (P[i, 1] + b * (P[:, 0] - P[i, 0]))) < 2.0
        if bi is None or inl.sum() > bi.sum(): bi = inl
    if bi is None or bi.sum() < mr: return None
    yref = float(P[bi, 0].mean()); A = np.vstack([np.ones(bi.sum()), P[bi, 0] - yref]).T; co = np.linalg.lstsq(A, P[bi, 1], rcond=None)[0]
    res = P[:, 1] - (co[0] + co[1] * (P[:, 0] - yref)); inl = np.abs(res) < 2.5; ys = np.sort(P[inl, 0]); runs = np.split(ys, np.nonzero(np.diff(ys) > 8)[0] + 1); run = max(runs, key=len)
    if len(run) < mr: return None
    return dict(a=float(co[0]), b=float(co[1]), y0=yref, ytop=float(run.min()), ybot=float(run.max()), n=int(len(run)), rms=float(np.std(res[inl])))
def rod_x(r, y): return r['a'] + r['b'] * (y - r['y0'])
def piece_mask(rgb, piece, box, hue=None):
    x0, y0, x1, y1 = box; im = Image.fromarray(rgb[y0:y1, x0:x1]).convert('HSV'); h = np.array(im).astype(int); H = h[..., 0] * 180 // 255
    (a, b), s, v = (hue or HUE)[piece]; hm = ((H >= a % 180) | (H <= b)) if a < 0 else ((H >= a) & (H <= b))
    return opened((hm & (h[..., 1] * 100 // 255 * 255 // 100 >= s) & (h[..., 2] >= v)).astype(np.uint8))
HUE_E = dict(HUE); HUE_E['ring_m'] = ((98, 128), 90, 60)      # B の外形用の色の範囲。青(中)は、上の面が明るく彩度が下がり、縁の影の暗い線で塊が上下に割れて、上の縁を見失った(前のカメラの位置の 231147 の 2 手目)ので、彩度の下限を 180 → 90 に下げた(T77、絵を見たあとに直した)。黄の彩度を上げる案は T76 で悪化
TILT_MIN_N, TILT_MIN_LW = 1000, 1.10      # (T103)主軸の角を出す塊の面積(画素)の下限・長軸 / 短軸の下限(丸い塊は主軸が決まらない)
def blob_axis(ys, xs):
    """(T103)塊の主軸の角[度](画像の縦から、上が右へ倒れると +。−90〜+90)。小さい(< TILT_MIN_N 画素)・丸い(長軸 / 短軸 < TILT_MIN_LW)ときは None。
    放した後の小(黄)は、棒の先に当たると手の中で回り、棒にもたれて斜めに乗る(T102: 斜め +48〜+82°、まっすぐ −1〜−5°)"""
    if len(ys) < TILT_MIN_N: return None
    cy, cx = ys.mean(), xs.mean(); w, v = np.linalg.eigh(np.cov(np.vstack([xs - cx, ys - cy])))
    if w[0] <= 0 or math.sqrt(w[1] / w[0]) < TILT_MIN_LW: return None
    v1 = v[:, 1]
    if v1[1] > 0: v1 = -v1
    return math.degrees(math.atan2(v1[0], -v1[1]))
def analyze(rgb, piece, level, dst, g, phi, tilt=None):
    """tilt = 斜めの線[度](None = 斜めでは ng にしない。ax は出す)"""
    o = dict(verdict='判定できない', why='', ax=None)
    d = find_disc(rgb, g[dst])
    if d is None: o['why'] = '円板が見つからない'; return o
    s = DISC_MM / d['w']; yct = d['fy'] - DISC_T * math.cos(phi) / s - .5 * d['w'] * math.sin(phi); o.update(disc=d, s=s, yct=yct)
    x0, x1 = int(d['cx'] - .5 * d['w']), int(d['cx'] + .5 * d['w']); y1 = int(yct + 25); y0 = max(int(yct - (175 + 46) * math.cos(phi) / s), 0); box = (x0, y0, x1, y1); blobs = []; pix = {}      # pix = 塊の画素(T103。主軸の角用。blobs の辞書に入れないのは、b in chain の比べで配列を比べないため)
    for pc in OD:
        L = label(piece_mask(rgb, pc, box, HUE_E))
        for n, ys, xs in L[:3]:
            if n < 150: continue
            h = ys.max() - ys.min() + 1
            if h < 12: continue
            blobs.append(dict(piece=pc, n=int(n), x0=int(xs.min() + x0), x1=int(xs.max() + x0), y0=int(ys.min() + y0), y1=int(ys.max() + y0), cx=float(np.median(xs[(ys >= ys.min() + .25 * h) & (ys <= ys.min() + .75 * h)])) + x0 if True else 0)); pix[id(blobs[-1])] = (ys, xs)
    # v2(答えを見たあとに足した): 積みの塊は円板の上から続いているものだけ使う。台座に向かう十字の腕の青・黄の帯が、積みの上の塊と取り違えられた(v1 で入った手 105 手のうち 43 手を誤って止めた)
    base = [b for b in blobs if b['y1'] >= yct - 8 and abs((b['x0'] + b['x1']) / 2 - d['cx']) <= .4 * d['w']]
    if base:
        chain = [max(base, key=lambda b: b['y1'])]
        for b in sorted(blobs, key=lambda b: -b['y1']):
            p = chain[-1]
            if b is chain[0] or b in chain or b['y0'] >= p['y0'] or b['y1'] < p['y0'] - 12 or abs((b['x0'] + b['x1']) / 2 - (p['x0'] + p['x1']) / 2) > .3 * d['w']: continue
            chain.append(b)
        o['all_blobs'] = blobs; blobs = chain
    o['blobs'] = blobs; exp = ROD_BASE + 46 * (level + 1); o['exp_top'] = exp
    rod = find_rod(rgb, d, 18); o['rod'] = rod
    if not blobs:
        o['verdict'] = '入っていない'; o['why'] = '柱の中にコマが無い'; return o
    top = min(blobs, key=lambda b: b['y0']); o['top'] = top; mine = [b for b in blobs if b['piece'] == piece]
    ytc = top['y0'] + .5 * OD[top['piece']] * math.sin(phi) / s; o['z_top'] = ROD_BASE + (yct - ytc) * s / math.cos(phi); o['dh'] = o['z_top'] - exp
    o['color_ok'] = top['piece'] == piece
    o['ax'] = blob_axis(*pix[id(top)]) if o['color_ok'] else None      # (T103)置いたコマ(一番上)の塊の主軸の角
    if rod is not None:
        xr = rod_x(rod, ytc); o['lat'] = (top['cx'] - xr) * s; o['rod_gap'] = (rod['ybot'] - ytc) * s / math.cos(phi)
    bad = []
    if not o['color_ok']: bad.append('上の色が違う(' + top['piece'] + ')')
    # (T84 の直し。答えを見たあと)高さの上側の許しを、積みの上の段(level 2 = 7 手目)だけ +15 mm に広げる。手がまだ積みの近くにあり、指が小の上にかかる画像で、入った手が +11〜+12 mm に出た
    # (124141 の 14 手目 +11.8、143440 の 7 手目 +10.8)。入っていない手の上側は、124141 の 35 行目 +18(手に持ったまま。T79 が先に止める)と 23 行目 +100 で、15 mm の外。下側(−10 mm)は変えない(40 行目 −15 を止める)
    # (T95)上側の +15 mm を level 1(真ん中に 2 段目を積む 3 手目など)にも広げる。20261220_080814 の 3 手目で、小が中の上に入っているのに +11・+10 mm で 2 回止めた(画像で確かめた)。棒の先に乗った形は、コマの底が棒の先(140 mm)にあるので、上は +70 mm 以上になり 15 mm の外
    if o['dh'] < -TOL['dh'] or o['dh'] > (TOL['dh_hi2'] if level >= 1 else TOL['dh']): bad.append(f'高さ {o["dh"]:+.0f} mm')
    # (v2b)横 lat は出すだけ。決めに使わない(入った手を 31 % 止めたため。T80)
    if 'rod_gap' in o and o['rod_gap'] > TOL['gap']: bad.append(f'棒が {o["rod_gap"]:.0f} mm 下まで見える')
    if tilt is not None and o['ax'] is not None and abs(o['ax']) > tilt: bad.append(f'斜め {o["ax"]:+.0f}°')      # (T103)
    o['verdict'] = '入っていない' if bad else '入った'; o['why'] = '、'.join(bad); return o
def piece_sil(rgb, piece, box):
    """塊の外形: 行ごとの左右の端。dict か None"""
    L = label(piece_mask(rgb, piece, box, HUE_E))
    if not L or L[0][0] < 200: return None
    n, ys, xs = L[0]; rows = {}
    order = np.argsort(ys); ys, xs = ys[order], xs[order]
    ur, st = np.unique(ys, return_index=True); en = list(st[1:]) + [len(ys)]
    for y, a, b in zip(ur, st, en): rows[int(y) + box[1]] = (float(xs[a:b].min()) + box[0], float(xs[a:b].max()) + box[0])
    return dict(rows=rows, n=int(n))
# ---- ここから T84 で書いた部分
def analyze_after(rgb, piece, level, dst, g, phi, tilt=None):
    """放したあとの 1 枚の判定(analyze の v2b + T103 の斜め)。dict(verdict: '入った' / '入っていない' / '判定できない', why, ax, ...)。tilt = 斜めの線[度](対象の手だけ渡す)"""
    return analyze(rgb, piece, level, dst, g, phi, tilt)
def choose_time(t_end, samples):
    """手の終わり + 0.5〜2.5 秒(0.5 秒おき 5 枚)のうち、土台の角度が行き先の棒から最も離れた時刻(k3_after の choose と同じ: 度を丸めて、同じなら遅いほう)。
    samples = [(時刻, |土台の角度 + dst|)](周期ごと)。1 秒以内に点が無い候補は選ばない。全部無ければ最後の候補"""
    c = []
    for i in range(1, 6):
        t = t_end + .5 * i; off = float('nan')
        if samples:
            j = min(range(len(samples)), key=lambda n: abs(samples[n][0] - t))
            if abs(samples[j][0] - t) < 1: off = samples[j][1]
        c.append((t, off))
    best = max(range(5), key=lambda i: (-1 if math.isnan(c[i][1]) else round(c[i][1], 0), i)); return c[best]
def nearest(imgs, t, tol=.12):
    b = min(imgs, key=lambda m: abs(m / 1000 - t)) if imgs else None
    return b if b is not None and abs(b / 1000 - t) <= tol else None
def list_imgs(d):
    """記録の cam2 の画像の名前(unix ミリ秒)の一覧。数でない名前・書きかけは除く"""
    try: names = os.listdir(os.path.join(d, 'cam2'))
    except OSError: return []
    out = []
    for n in names:
        if n.endswith('.jpg') and n[:-4].isdigit(): out.append(int(n[:-4]))
    return sorted(out)
def read_rgb_file(path): return np.array(Image.open(path).convert('RGB'))
def read_rgb(d, ms): return read_rgb_file(os.path.join(d, 'cam2', f'{ms}.jpg'))
class Geo:
    """記録ごとのカメラの値: 見下ろす角 phi[rad](円板の縦横比の中央値)と、台座ごとの円板の見込みの位置 g(既定からのずれが 8 画素を越えたら、見つけた位置に替える)"""
    def __init__(s, phi, g, n): s.phi, s.g, s.n = phi, g, n
def make_geo(d, n=12):
    ims = list_imgs(d)
    if len(ims) < 3: return None
    ims = ims[::max(len(ims) // n, 1)]; phs = []; pos = {a: [] for a in GUESS}
    for ms in ims:
        try: rg = read_rgb(d, ms)
        except Exception: continue
        for ang in GUESS:
            dd = find_disc(rg, GUESS[ang]); pp = pitch(dd['w'], dd['h']) if dd else None
            if pp: phs.append(pp); pos[ang].append((dd['cx'], (dd['ty'] + dd['fy']) / 2))
    if len(phs) < 3: return None
    g = dict(GUESS)
    for ang, v in pos.items():
        if len(v) >= 3:
            cx, cy = float(np.median([x[0] for x in v])), float(np.median([x[1] for x in v]))
            if abs(cx - GUESS[ang][0]) > 8 or abs(cy - GUESS[ang][1]) > 8: g[ang] = (int(cx), int(cy))
    return Geo(float(np.median(phs)), g, len(phs))
ROD_REJ_PX, ROD_REJ_N = 3.0, 5      # (T100)棒の線の外れ値: 3 本たまったあと、新しい線の棒の先の x が中央値の線から 3 画素を越えたら捨てる。続けて 5 回外れたら(台座が動いた)その線へ入れ替える。
# T99 の 290 枚(10 手)の再生: 下ろす終わりに指の白い縁を拾う跳び(12・15 画素)が 0.4 画素以下になり、待つ間の棒の線と判断の e は変わらない(差 0.00 mm)。N = 3・4 では seg 10 の汚れた線(続けて 4 回)を受け入れて跳んだ(docs/サブエージェント/進み/T100_結果.md)
def measure_watch(rgb, piece, dst, g, phi, zh, rods, rej=None, top_b=None):
    """(T81 の 1 枚ぶん)置く間の 1 枚から、隙間 g_img・入口のずれ e(横・奥行き)・傾き θ を出す。zh = 手先の実際の高さ[mm]。rods = 最近の棒の線の列(中央値で固定の線にする。更新する)。
    rej(T100)= 続けて外れた線の列(更新する。None なら外れ値を持ち越さない = 1 枚ごとに数え直す)。
    top_b(T108)= 上の口のずれ e_top を測るときの棒の線の傾き(None = 測らない)。測ると o['top'](mm か None)・o['top_why']・ov['top'] = [xo, yo, 棒の線の x] を足す(ほかの値は変えない)。
    dict(ok, why, g, lat, dep, theta, ov)。ov(T91)= 画面の重ね描き用の画素の値(元の画像の画素。決めには使わない。途中で止まったときは、そこまでの分)"""
    o = dict(ok=False, why='', g=None, lat=None, dep=None, theta=None); ov = o['ov'] = dict(size=[int(rgb.shape[1]), int(rgb.shape[0])])
    if phi is None or zh is None: o['why'] = '見下ろす角が無い'; return o
    d = find_disc(rgb, g[dst])
    if d is None: o['why'] = '円板が見つからない'; return o
    s = DISC_MM / d['w']; cp, sp = math.cos(phi), math.sin(phi); yct = d['fy'] - DISC_T * cp / s - .5 * d['w'] * sp; yax = lambda z: yct - (z - ROD_BASE) * cp / s
    ov.update(disc=dict(cx=d['cx'], w=d['w'], fy=d['fy'], ty=d['ty']), s=s)
    r = find_rod(rgb, d, 18)
    if r and r['rms'] <= 1.5 and abs(r['b']) < .25:
        new = (rod_x(r, yct), r['b']); rej = [] if rej is None else rej
        if len(rods) >= 3:      # (T100)外れ値を捨てる。比べるのは棒の先(高さ 140 mm)の x
            yt = yax(ROD_TOP); x0_ = float(np.median([x[0] for x in rods])); b0_ = float(np.median([x[1] for x in rods]))
            if abs((new[0] + new[1] * (yt - yct)) - (x0_ + b0_ * (yt - yct))) > ROD_REJ_PX:
                rej.append(new); o['rod_rej'] = len(rej)
                if len(rej) >= ROD_REJ_N: rods[:] = rej[-5:]; rej.clear()      # 続けて外れた: 台座が動いたとみて入れ替える
                new = None
            else: rej.clear()
        if new: rods.append(new); del rods[:-5]
    if not rods: o['why'] = '棒の線が取れない'; return o
    xr0 = float(np.median([x[0] for x in rods])); br = float(np.median([x[1] for x in rods])); rx = lambda y: xr0 + br * (y - yct)
    ov['rod'] = [rx(yct), yct, rx(yax(ROD_TOP)), yax(ROD_TOP)]      # 棒の線: 根もと(高さ 15 mm)と棒の先(140 mm)
    xt = rx(yax(ROD_TOP)); box = (max(int(xt - 110), 0), max(int(yax(ROD_TOP) - 150), 0), int(xt + 110), int(yax(ROD_TOP) + 60)); sil = piece_sil(rgb, piece, box)
    if not sil: o['why'] = 'コマの色の塊が無い'; return o
    if top_b is not None:      # (T108)上の口のずれ(棒の先は上の rods の線のまま = T100 の拒みのまま。傾きだけ top_b)
        tp = top_e(sil, piece, s, sp, box[1], xt, yax(ROD_TOP), top_b); o['top'] = tp['e_top']; o['top_why'] = tp['why']
        if tp['e_top'] is not None: ov['top'] = [tp['xo'], tp['yo'], tp['xl']]
    ys = np.array(sorted(sil['rows'])); L = np.array([sil['rows'][y][0] for y in ys]); R = np.array([sil['rows'][y][1] for y in ys]); ybot = ys.max(); ytop = ys.min(); hh = ybot - ytop + 1; mid = (L + R) / 2; lo = ys >= ybot - .5 * hh
    if lo.sum() < 8: o['why'] = 'コマの塊が小さい'; return o
    be, al = np.polyfit(ys[lo], mid[lo], 1); ybc = ybot - .5 * OD[piece] * sp / s; xbc = al + be * ybc
    ov.update(sil=[[int(y), float(a), float(b)] for y, a, b in zip(ys[::3], L[::3], R[::3])], axis=[float(al + be * ytop), float(ytop), float(xbc), float(ybc)], bc=[float(xbc), float(ybc)], rod_bc=[rx(ybc), float(ybc)], e_px=float(xbc - rx(ybc)))      # コマの外形(3 行おき)・中心線・底の中心・その高さの棒・横のずれ(画素)
    o.update(ok=True, g=ROD_BASE + (yct - ybc) * s / cp - ROD_TOP, lat=(xbc - rx(ybc)) * s, dep=(yax(zh - 34) - ybc) * s / sp, theta=math.degrees(math.atan(be) - math.atan(br))); return o

# ---- (T108)上の口で測る(記録だけ。腕の動き・判定には使わない)
TOP_B0, TOP_B_RANGE = -0.147, (-0.20, -0.10)      # 棒の線の傾き(画素/画素。x = … + b·y)の既定と許す範囲。T106: 空の右の台座の全長の線 −0.145〜−0.159(22 回)
TOP_W = (0.9, 1.4)      # 口の幅(黄の塊の上の楕円の横の長さ、画素)÷(外径 / s)の許す範囲(T108 の記録で 1.15〜1.2)
TOP_WTOL, TOP_MIDTOL = 0.12, 4.0      # 中心の帯の行の幅が W から ±12 % を越える(指・ほかの物で切れる・つながる)、帯の中心の幅が 4 画素を越える(歪む)と測らない
def top_mouth(sil, piece, s, sp, ywin=None):
    """(T108)小などの輪の上の口(上の面の楕円)の中心 (xo, yo)[画素]。sil = piece_sil の結果、s = mm/画素、sp = sin φ、ywin = 探した窓の上の端 y。
    口の中は内側の壁も同じ黄で、「黄の中の穴」は待つ間の画像では閉じない(T102 ring_img の口の割合 0.000)。そこで外の楕円(口と同じ中心)を塊の上の端から読む:
      W = 上から 3b0 行の幅の 90 % 点(楕円の横の長さ)、b = W/2·sin φ(楕円の縦の半分)、y80 = 幅が 0.8 W に届く最初の行(楕円なら上の端から 0.4 b)、
      yo = y80 + 0.6 b、xo = 行 yo − 0.2 b 〜 yo + 0.8 b の左右の端の中点の平均(この行は輪の上の端から約 11 mm まで = 指より上)。
    dict(xo, yo, w, why) か dict(xo=None, why)"""
    ys = np.array(sorted(sil['rows'])); L = np.array([sil['rows'][y][0] for y in ys]); R = np.array([sil['rows'][y][1] for y in ys]); w = R - L + 1; mid = (L + R) / 2
    ytop = ys.min()
    if ywin is not None and ytop <= ywin + 1: return dict(xo=None, why='口が窓の上の端で切れる')
    b0 = .5 * OD[piece] * sp / s; band = ys <= ytop + 3 * b0
    if band.sum() < 6: return dict(xo=None, why='口の行が少ない')
    W = float(np.percentile(w[band], 90))
    if not TOP_W[0] <= W * s / OD[piece] <= TOP_W[1]: return dict(xo=None, why=f'口の幅 {W:.0f} 画素がおかしい')
    b = .5 * W * sp; i80 = np.nonzero(w >= .8 * W)[0]
    if not len(i80): return dict(xo=None, why='口の楕円が見えない')
    yo = float(ys[i80[0]] + .6 * b); sel = (ys >= yo - .2 * b) & (ys <= yo + .8 * b)
    if sel.sum() < max(4, int(.6 * b)): return dict(xo=None, why='口の帯の行が少ない')
    if np.any(np.abs(w[sel] - W) > TOP_WTOL * W): return dict(xo=None, why='口が指・ほかの物で切れる')
    if np.ptp(mid[sel]) > TOP_MIDTOL: return dict(xo=None, why='口の形が歪む')
    return dict(xo=float(mid[sel].mean()), yo=yo, w=W, why='')
TOP_B_N = 6      # (T108)棒の全長の傾きを測る画像の数(窓の中から等間隔)
def rod_b_full(rgb, g):
    """(T108)空の右の台座の棒の全長の線の傾き b(画素/画素)か None。棒が根もとから先まで見えること(つながった点 ≥ 0.6 × 棒の長さの画素)"""
    d = find_disc(rgb, g)
    if d is None: return None
    r = find_rod(rgb, d)
    if not r or r['rms'] > 1.5 or abs(r['b']) >= .25: return None
    s = DISC_MM / d['w']
    if r['n'] < .6 * (ROD_TOP - ROD_BASE) * .78 / s: return None      # cos 38.4° ≈ 0.78
    return r['b']
def top_e(sil, piece, s, sp, ywin, xt, ytip, b):
    """(T108)上の口のずれ e_top[mm] = (xo − (xt + b·(yo − ytip)))·s。棒の線は「傾き b を固定・位置は棒の先 (xt, ytip)」(T106 の e4 の線)。s = 円板の幅から出した mm/画素(今の e と同じ)。
    dict(e_top, xo, yo, xl, why)。測れないときは e_top = None"""
    m = top_mouth(sil, piece, s, sp, ywin)
    if m['xo'] is None: return dict(e_top=None, why=m['why'])
    xl = xt + b * (m['yo'] - ytip); return dict(e_top=float((m['xo'] - xl) * s), xo=m['xo'], yo=m['yo'], xl=float(xl), why='')

# ---- (T100)試し B: つかんだ直後のコマのずれ D(T98 の grip_img.py の方法を移した)
GRIP_BOX = (200, 150, 400, 420)      # コマを探す窓(左の台座でつかんで閉じ終わり〜z185 の範囲。1280×720)
GRIP_DXY, GRIP_WIN = (107, 43), (35, 22)      # 手の黒い面を探す窓の中心 = (コマの中心 xc + 107, コマの上の端 + 43)、その ±35×±22 画素(T98 の 16 手の中央値。窓の中心にだけ使う)
GRIP_BASE = {'ring_l': -111.516}      # 高い型(入った手)の d = xc − hx の中央値[画素]。持ち上げで手先(見かけ)が 150 mm を越えた時(z150)。T98_スクリプト/m23_base.json
GRIP_Z, GRIP_D_MAX = 150.0, 15.0      # 測る高さ[mm]・これより |D| が大きいと測り違いとみる[mm](T98 の 23 手は −8.8〜+0.9)
def grip_offset(rgb, piece, src):
    """(T100)左の台座(src −60)でつかんで持ち上げた直後(z150)の cam2 の 1 枚から、指の中のコマの奥行きのずれ D[mm] を出す。
    D = (d − 基準) × 外径 / wpx。d = コマの中心 xc − 手の黒いモーターの面の重心 hx(画素)。コマは上から 20〜55 % の行だけ(下は指に隠れる)。
    負 = 画像の左 = 腕から遠い向き = 指先の側。dict(D, d, xc, wpx, hx, hy, ytop) か dict(D=None, why)"""
    if piece not in GRIP_BASE: return dict(D=None, why=f'{piece} の基準が無い(大 ring_l だけ)')
    if src != -60: return dict(D=None, why='左の台座でつかむ手だけ測れる')
    sil = piece_sil(rgb, piece, GRIP_BOX)
    if not sil: return dict(D=None, why='コマの色の塊が無い')
    ys = np.array(sorted(sil['rows'])); L = np.array([sil['rows'][y][0] for y in ys]); R = np.array([sil['rows'][y][1] for y in ys]); y0, y1 = ys.min(), ys.max(); h = y1 - y0 + 1
    sel = (ys >= y0 + .20 * h) & (ys <= y0 + .55 * h)
    if sel.sum() < 5: return dict(D=None, why='コマの塊が小さい')
    xc = float(np.median((L[sel] + R[sel]) / 2)); wpx = float(np.median(R[sel] - L[sel] + 1))
    if not 40 <= wpx <= 75: return dict(D=None, why=f'コマの幅 {wpx:.0f} 画素がおかしい')
    cx, cy = int(xc + GRIP_DXY[0]), int(y0 + GRIP_DXY[1]); hw, hh = GRIP_WIN; x0, y0w = max(cx - hw, 0), max(cy - hh, 0)
    a = rgb[y0w:cy + hh, x0:cx + hw].astype(int); m = opened((a.max(2) < 70).astype(np.uint8)); B = label(m)
    if not B or B[0][0] < 150: return dict(D=None, why='手の黒い面が見つからない')
    n, bys, bxs = B[0]; hx = float(bxs.mean() + x0); hy = float(bys.mean() + y0w); d = xc - hx; D = (d - GRIP_BASE[piece]) * OD[piece] / wpx
    if abs(D) > GRIP_D_MAX: return dict(D=None, why=f'ずれ {D:+.1f} mm が大きすぎる(測り違い)', d=d)
    return dict(D=float(D), d=float(d), xc=xc, wpx=wpx, hx=hx, hy=hy, ytop=float(y0))

class CamCheck:
    """別の糸。頼み(放したあとの確かめ 1 件・置く間の測り 1 件(最新だけ)・カメラの値の準備)を 1 つずつ受け、結果を辞書に置く。周期の側は submit_*・take_*・watch_last を呼ぶだけ(待たない・画像に触らない)"""
    def __init__(s):
        s.cv = threading.Condition(); s.after = None; s.watch = None; s.warm_d = None; s.res = {}; s.wres = None; s.geo = {}; s.geo_try = {}; s.rods = {}; s.last_w = {}; s.th = None; s.run = True
        s.rej = {}; s.rods_key = {}; s.grip = None; s.gres = {}      # (T100)外れた線の列・rods を作った手の鍵(手が変われば空にする)・つかんだずれの頼みと結果
        s.busy = False
        s.rbj = None; s.rbres = {}; s.rodb = {}      # (T108)棒の全長の傾きの頼み・結果・記録ごとの値
    def start(s):
        if s.th is None and ok: s.th = threading.Thread(target=s._loop, daemon=True); s.th.start()
    def close(s):
        with s.cv: s.run = False; s.cv.notify_all()
        if s.th: s.th.join(1)
    def warm(s, d):
        """この記録のカメラの値(見下ろす角など)を、別の糸で準備する(あれば何もしない。失敗は 10 秒おいて再び)"""
        with s.cv:
            if d in s.geo or time.time() - s.geo_try.get(d, 0) < 10: return
            s.warm_d = d; s.cv.notify()
    def submit_after(s, job):
        with s.cv: s.after = job; s.cv.notify()
    def take_after(s, jid):
        with s.cv: return s.res.pop(jid, None)
    def submit_grip(s, job):
        """(T100)つかんだずれ D の測り。job: id, dir, piece, src, t(手先が 150 mm を越えた時刻), now"""
        with s.cv: s.grip = job; s.cv.notify()
    def take_grip(s, jid):
        with s.cv: return s.gres.pop(jid, None)
    def submit_rodb(s, job):
        """(T108)右の台座が空のときの棒の全長の傾き。job: id, dir, t0, t1(画像の時刻の窓、unix 秒)"""
        with s.cv: s.rbj = job; s.cv.notify()
    def take_rodb(s, jid):
        with s.cv: return s.rbres.pop(jid, None)
    def submit_watch(s, req):
        with s.cv:
            if s.watch is not None or s.busy: return False
            s.watch = req; s.cv.notify(); return True
    def watch_last(s):
        with s.cv: return s.wres
    def _loop(s):
        while True:
            with s.cv:
                while s.run and s.after is None and s.watch is None and s.warm_d is None and s.grip is None and s.rbj is None: s.cv.wait(.5)
                if not s.run: return
                job, s.after = s.after, None
                gj, s.grip = (s.grip, None) if job is None else (None, s.grip)      # (T100)つかんだずれは、確かめの次で、置く間の測りより先
                rj, s.rbj = (s.rbj, None) if job is None and gj is None else (None, s.rbj)      # (T108)棒の全長の傾きは、つかんだずれの次
                req, s.watch = (s.watch, None) if job is None and gj is None and rj is None else (None, s.watch)
                wd, s.warm_d = (s.warm_d, None) if job is None and req is None and gj is None and rj is None else (None, s.warm_d)
                s.busy = True
            try:
                if job is not None: r = s._do_after(job)
                elif gj is not None: r = s._do_grip(gj)
                elif rj is not None: r = s._do_rodb(rj)
                elif req is not None: r = s._do_watch(req)
                elif wd is not None: s._do_warm(wd); r = None
                else: r = None
            except Exception as e:      # 解析の失敗は「判定できない」。糸は続ける
                r = dict(verdict='判定できない', why=f'解析の失敗({type(e).__name__})') if job is not None else dict(b=TOP_B0, n=0, src='default', why=f'解析の失敗({type(e).__name__})') if rj is not None else dict(D=None, why=f'解析の失敗({type(e).__name__})') if gj is not None else (dict(ok=False, why=f'解析の失敗({type(e).__name__})', t_img=None) if req is not None else None)
            with s.cv:
                s.busy = False
                if job is not None: s.res[job['id']] = r
                elif gj is not None: s.gres[gj['id']] = r
                elif rj is not None: s.rbres[rj['id']] = r
                elif req is not None and r is not None: s.wres = dict(r, t_done=time.time(), key=req.get('key'))
    def _do_warm(s, d):
        g = make_geo(d); s.geo_try[d] = time.time()
        if g: s.geo[d] = g
    def _geo(s, d):
        if d not in s.geo: s._do_warm(d)
        return s.geo.get(d)
    def _do_after(s, job):
        """job: id, dir, piece, level, dst, t(選んだ時刻), now(頼んだ時刻)。dict(verdict, why, age, t_img)"""
        d = job['dir']; t0 = time.perf_counter(); ims = list_imgs(d)
        if not ims: return dict(verdict='判定できない', why='画像が無い', ms=0)
        last = ims[-1] / 1000
        if job['now'] - last > STALE: return dict(verdict='判定できない', why=f'画像が古い({job["now"] - last:.1f} 秒前が最新)', age=job['now'] - last)
        m = nearest(ims, job['t'])
        if m is None: return dict(verdict='判定できない', why='選んだ時刻の画像が無い')
        geo = s._geo(d)
        if geo is None: return dict(verdict='判定できない', why='カメラの値(見下ろす角)が出せない')
        rgb = None
        for c in (m, *sorted([x for x in ims if abs(x - m) <= 200 and x != m], key=lambda x: abs(x - m))[:2]):      # 書きかけで読めないときは、近い画像
            try: rgb = read_rgb(d, c); m = c; break
            except Exception: pass
        if rgb is None: return dict(verdict='判定できない', why='画像が読めない')
        res = analyze_after(rgb, job['piece'], job['level'], job['dst'], geo.g, geo.phi, job.get('tilt'))
        return dict(verdict=res['verdict'], why=res['why'], t_img=m / 1000, age=job['now'] - m / 1000, ms=round(1000 * (time.perf_counter() - t0)), dh=res.get('dh'), lat=res.get('lat'), rod_gap=res.get('rod_gap'), ax=res.get('ax'))
    def _do_grip(s, job):
        """(T100)job の時刻 t に一番近い cam2 の 1 枚(±0.15 秒)で grip_offset。dict(D, why, t_img, ms)"""
        d = job['dir']; t0 = time.perf_counter(); ims = list_imgs(d)
        if not ims: return dict(D=None, why='画像が無い')
        m = nearest(ims, job['t'], .15)
        if m is None: return dict(D=None, why='その時刻の画像が無い')
        try: rgb = read_rgb(d, m)
        except Exception: return dict(D=None, why='画像が読めない')
        r = grip_offset(rgb, job['piece'], job['src']); r.update(t_img=m / 1000, ms=round(1000 * (time.perf_counter() - t0))); return r
    def _do_rodb(s, job):
        """(T108)窓 [t0, t1] の cam2 の画像(等間隔に TOP_B_N 枚まで)で rod_b_full の中央値。TOP_B_RANGE の外・1 枚も測れない → 既定 TOP_B0。
        記録ごとに覚える(s.rodb[dir]。置く間の上の口の測りが使う)。dict(b, n, src = 'meas' / 'default', why, ms)"""
        d = job['dir']; t0 = time.perf_counter(); ims = [m for m in list_imgs(d) if job['t0'] <= m / 1000 <= job['t1']]; geo = s._geo(d); g = (geo.g if geo else GUESS)[60]
        bs = []
        for m in ims[::max(len(ims) // TOP_B_N, 1)][:TOP_B_N]:
            try: b = rod_b_full(read_rgb(d, m), g)
            except Exception: b = None
            if b is not None: bs.append(b)
        bm = float(np.median(bs)) if bs else None
        if bm is not None and TOP_B_RANGE[0] <= bm <= TOP_B_RANGE[1]: b, src, why = bm, 'meas', ''
        else: b, src, why = TOP_B0, 'default', ('画像が無い' if not ims else '測れない' if bm is None else f'測った {bm:+.3f} が範囲の外')
        s.rodb[d] = b; return dict(b=b, n=len(bs), src=src, why=why, meas=bm, ms=round(1000 * (time.perf_counter() - t0)))
    def _do_watch(s, req):
        """req: key, dir, piece, dst, zh。新しい画像が無ければ None"""
        d = req['dir']; ims = list_imgs(d)
        if not ims: return dict(ok=False, why='画像が無い', t_img=None)
        m = ims[-1]; geo = s.geo.get(d)
        if time.time() - m / 1000 > STALE: return dict(ok=False, why=f'画像が古い({time.time() - m / 1000:.1f} 秒前が最新)', t_img=m / 1000)
        if geo is None: s.warm(d); return dict(ok=False, why='カメラの値を準備中', t_img=m / 1000)
        if s.last_w.get(d) == m: return None
        rgb = None
        for c in (m, *(ims[-2:-1])):
            try: rgb = read_rgb(d, c); m = c; break
            except Exception: pass
        if rgb is None: return dict(ok=False, why='画像が読めない', t_img=None)
        rk = (d, req['dst'])
        if s.rods_key.get(rk, 'none') != req.get('key'): s.rods[rk] = []; s.rej[rk] = []; s.rods_key[rk] = req.get('key')      # (T100)手が変われば棒の線を空にする(前の手の終わりの汚れた線を持ち越さない。T99 §3.3)
        s.last_w[d] = m; kw = dict(top_b=s.rodb.get(d, TOP_B0)) if req.get('top') else {}      # (T108)top = 上の口のずれも(棒の傾きは、この記録で測った値か既定)
        r = measure_watch(rgb, req['piece'], req['dst'], geo.g, geo.phi, req['zh'], s.rods.setdefault(rk, []), s.rej.setdefault(rk, []), **kw); r['t_img'] = m / 1000; return r
