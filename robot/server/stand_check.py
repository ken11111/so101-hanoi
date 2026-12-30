"""台座を合わせる(2026-12-13 段階 3、計画の A-1)。cam2 の画像で、3 つの台座の中心を基準の画像と比べ、ずれを mm で出す。腕には触らない
  基準を取る:   python stand_check.py --ref        (台座を置きたい所に置き、腕は始めの姿勢で)
  合わせる:     python stand_check.py              (基準からのずれと、動かす向きを出す。2 mm 以内なら OK)
  画像を指定:   --image <jpg>   キットの場所: --kit <フォルダ>(既定はこのファイルの 2 つ上)   基準のファイル: --ref-file <json>
画像は、指定がなければ data/*/cam2/ の一番新しい jpg(画面が cam2 を記録している間に作られる)。numpy と Pillow だけを使う。
台座の横の位置 = 白い所(彩度 60 以下・明るさ 150 以上)の、幅が最大の 0.92 倍以上の行の、左右の端の中点の中央値。奥行きの位置 = 手前の下の縁(コマの塔で隠れない)。
横の mm = 画素 × 81 / 台座の幅[画素]。奥行きの mm = 画素 × 81 / (幅 × sin α)。α(見下ろす角)は、高さ/幅 = sin α + (15/81) cos α(台座の厚さ 15 mm)から、空の台座で出す。
cam2 が動いたかは、画像全体の明るさの位相相関で見る(2 画素以上で「動いた」)"""
import argparse, glob, json, math, os, sys, time
import numpy as np
from PIL import Image, ImageDraw
DISC_MM, THICK_MM, TOL_MM, CAM_PX = 81.0, 15.0, 2.0, 2.0
GUESS = {-60: (270, 235), 0: (447, 400), 60: (831, 375)}      # 2026-12-13 10:45 以降の cam2(1280×720)での台座の置き場所。基準を取るときの探す所
TOP = 215      # (2026-12-13 15 時)台座の上面だけを白とみなす明るさ。150 では、計測用の PC の机の照り返しが台座とつながった
def white(a, lo=150):
    a = a.astype(np.float32); mx = a.max(2); mn = a.min(2)
    return ((mx - mn) / np.maximum(mx, 1) * 255 <= 60) & (mx >= lo)
def disc(m, c, w):
    """c の周り ±w 画素で台座を探す。(中心 x, 手前の下の縁 y, 幅, 高さ) か None。
    1 回目: 行ごとの一番長い白の続きで、おおよその中心と幅。2 回目: その左右 0.7 幅の帯の中だけで、左右の端の中点(コマの塔で真ん中が隠れても取れる)。
    下の縁は、幅が最大の行から下へ、幅 0.3 以上の白が続く最後の行(コマの塔は台座の上・奥を隠すが、手前の下の縁は隠さない)"""
    x0, y0 = int(round(c[0])), int(round(c[1])); ya, xa = max(0, y0 - w), max(0, x0 - w); sub = m[ya:y0 + w, xa:x0 + w]; run = []
    for i, r in enumerate(sub):
        j = np.nonzero(np.diff(np.concatenate([[0], r.astype(np.int8), [0]])))[0]
        if len(j): k = np.argmax(j[1::2] - j[::2]); run.append((i, j[2 * k], j[2 * k + 1]))
    if len(run) < 10: return None
    L = np.array([b - a for _, a, b in run]); sel = [r for r, s_ in zip(run, L) if s_ >= 0.92 * L.max()]; cx1 = np.median([(a + b) / 2 for _, a, b in sel]); w1 = L.max()
    lo, hi = int(max(0, cx1 - 0.7 * w1)), int(cx1 + 0.7 * w1) + 1; band = sub[:, lo:hi]; rows = {}
    for i, r in enumerate(band):
        j = np.nonzero(r)[0]
        if len(j) > 5: rows[i] = (lo + j.min(), lo + j.max())
    if len(rows) < 10: return None
    sp = {i: b - a for i, (a, b) in rows.items()}; mx = max(sp.values()); sel = [i for i, v in sp.items() if v >= 0.92 * mx]
    cx = float(np.median([(rows[i][0] + rows[i][1]) / 2 for i in sel])); i0 = max(sel, key=lambda i: sp[i]); top = bot = i0
    while bot + 1 in sp and sp[bot + 1] >= 0.3 * mx: bot += 1
    while top - 1 in sp and sp[top - 1] >= 0.3 * mx: top -= 1
    return xa + cx, float(ya + bot), int(mx), int(bot - top)
def blobs(m):
    """白のつながった塊(4 近傍)に分ける。[(y の配列, x の配列)]。小さい塊(300 画素未満)は捨てる"""
    lab = np.zeros(m.shape, np.int32); out = []; H, W = m.shape
    for y0, x0 in zip(*np.nonzero(m)):
        if lab[y0, x0]: continue
        n = len(out) + 1; lab[y0, x0] = n; st = [(y0, x0)]; ys = []; xs = []
        while st:
            y, x = st.pop(); ys.append(y); xs.append(x)
            for v, u in ((y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)):
                if 0 <= v < H and 0 <= u < W and m[v, u] and not lab[v, u]: lab[v, u] = n; st.append((v, u))
        out.append((np.array(ys), np.array(xs)))
    return [b for b in out if len(b[0]) >= 300]
def find(m, c, w):
    """(2026-12-13 15 時)c の周り ±w で台座を探して測る。(中心 x, 手前の下の縁 y, 幅, 高さ) か None。
    白をつながった塊に分け、横に並ぶ塊はまとめる(コマの塔が上面を左右に割るため)。幅 60〜180、高さ/幅 0.3〜1.0 のうち c に一番近いものだけで測る。
    机の照り返しや奥の白い物を拾わないため"""
    x0, y0 = int(round(c[0])), int(round(c[1])); ya, xa = max(0, y0 - w), max(0, x0 - w); sub = m[ya:y0 + w, xa:x0 + w]
    B = [[ys, xs] for ys, xs in blobs(sub)]; merged = True
    while merged:      # 縦に半分以上重なり、横のすき間が 60 画素以内の塊をまとめる
        merged = False
        for a in range(len(B)):
            for b in range(a + 1, len(B)):
                (ya1, ya2, xa1, xa2), (yb1, yb2, xb1, xb2) = [(q[0].min(), q[0].max(), q[1].min(), q[1].max()) for q in (B[a], B[b])]
                ov = min(ya2, yb2) - max(ya1, yb1); gap = max(xa1, xb1) - min(xa2, xb2)
                if ov >= 0.5 * min(ya2 - ya1, yb2 - yb1) and gap <= 60 and max(xa2, xb2) - min(xa1, xb1) <= 180:
                    B[a] = [np.concatenate([B[a][0], B[b][0]]), np.concatenate([B[a][1], B[b][1]])]; del B[b]; merged = True; break
            if merged: break
    best = None
    for ys, xs in B:
        bw, bh = xs.max() - xs.min() + 1, ys.max() - ys.min() + 1
        if not (60 <= bw <= 180 and 0.3 <= bh / bw <= 1.0): continue
        d = math.hypot(xa + (xs.max() + xs.min()) / 2 - x0, ya + (ys.max() + ys.min()) / 2 - y0)
        if best is None or d < best[0]: best = (d, ys, xs)
    if best is None: return None
    ys, xs = best[1], best[2]; rows = {}
    for y in np.unique(ys): x = xs[ys == y]; rows[int(y)] = (x.min(), x.max())
    sp = {i: b - a for i, (a, b) in rows.items()}; mx = max(sp.values()); sel = [i for i, v in sp.items() if v >= 0.92 * mx]
    cx = float(np.median([(rows[i][0] + rows[i][1]) / 2 for i in sel])); i0 = max(sel, key=lambda i: sp[i]); top = bot = i0
    while bot + 1 in sp and sp[bot + 1] >= 0.3 * mx: bot += 1
    while top - 1 in sp and sp[top - 1] >= 0.3 * mx: top -= 1
    return xa + cx, float(ya + bot), int(mx), int(bot - top)
def sin_a(w, h):
    """高さ/幅 = sin α + t cos α を α について解く"""
    t = THICK_MM / DISC_MM; r = min(h / w, math.hypot(1, t) - 1e-9); p = math.atan2(t, 1)
    return math.sin(math.asin(r / math.hypot(1, t)) - p)
def gray(a): return np.asarray(Image.fromarray(a).convert('L').resize((320, 180)), np.float32)
def shift(a, b):
    """b が a からどれだけ動いたか [元の画素](x, y)"""
    win = np.outer(np.hanning(180), np.hanning(320)); A = np.fft.fft2((a - a.mean()) * win); B = np.fft.fft2((b - b.mean()) * win)
    R = B * np.conj(A); R /= np.maximum(np.abs(R), 1e-9); c = np.abs(np.fft.ifft2(R)); y, x = np.unravel_index(np.argmax(c), c.shape)
    return (x if x < 160 else x - 320) * 4, (y if y < 90 else y - 180) * 4
def latest(kit):
    f = sorted(glob.glob(os.path.join(kit, 'data', '*', 'cam2', '*.jpg')), key=lambda p: (os.path.basename(os.path.dirname(os.path.dirname(p))), os.path.basename(p)))
    if not f: sys.exit('cam2 の画像が見つからない(画面で cam2 を映し、記録しているか)')
    return f[-1]
def make_ref(A, img, rf):
    """基準を取って rf(json)と、その横に背景の明るさ(_gray.npy)を書く。台座が見つからなければ ValueError"""
    m = white(A, TOP); D = {k: find(m, c, 130) for k, c in GUESS.items()}
    bad = [k for k, d in D.items() if d is None or not 60 <= d[2] <= 180]
    if bad: raise ValueError(f'台座が見つからない: {bad}° の棒。cam2 の置き場所が 12-13 と違うかもしれない')
    sa = float(np.median([min(d[3] / d[2], 0.99) for d in D.values()]))      # 上面の楕円の 高さ/幅 = sin α。コマの塔が載った台座は低く出るので、中央値
    np.save(os.path.splitext(rf)[0] + '_gray.npy', gray(A))
    R = dict(made=time.strftime('%Y-%m-%d %H:%M:%S'), image=img, mask='top', sin_a=round(sa, 4), size=[int(A.shape[1]), int(A.shape[0])], discs={str(k): [round(v, 2) for v in d] for k, d in D.items()})
    with open(rf, 'w', encoding='utf-8') as f: json.dump(R, f, ensure_ascii=False, indent=1)
    return R
def load_ref(rf):
    if not os.path.exists(rf): return None, None
    with open(rf, encoding='utf-8') as f: R = json.load(f)
    return R, np.load(os.path.splitext(rf)[0] + '_gray.npy')
def analyze(A, R, G):
    """基準 R(json)・G(背景の明るさ)と比べる。画素は元の画像の座標。ex: + = 画面の右、ey: + = 手前[mm]"""
    if R.get('mask') != 'top': raise ValueError('基準が古い作り方(2026-12-13 15 時より前)。基準を取り直す')
    m = white(A, TOP); sa = R['sin_a']; dx, dy = shift(G, gray(A)); cam_ok = math.hypot(dx, dy) < CAM_PX; ok = cam_ok; out = []
    for k, r in R['discs'].items():
        d = find(m, (r[0] + dx, r[1] + dy), 90); e = dict(rod=int(k), ref=[float(r[0] + dx), float(r[1] + dy), float(r[2])], now=None, ex=None, ey=None, good=False, move='見つからない')
        if d is not None:
            ex = (d[0] - r[0] - dx) * DISC_MM / r[2]; ey = (d[1] - r[1] - dy) * DISC_MM / (r[2] * sa); ex, ey = float(ex), float(ey); good = bool(abs(ex) <= TOL_MM and abs(ey) <= TOL_MM)
            mv = ([f'画面の{"左" if ex > 0 else "右"}へ {abs(ex):.1f} mm'] if abs(ex) > TOL_MM else []) + ([f'{"奥" if ey > 0 else "手前"}へ {abs(ey):.1f} mm'] if abs(ey) > TOL_MM else [])
            e.update(now=[float(d[0]), float(d[1]), int(d[2])], ex=round(ex, 1), ey=round(ey, 1), good=good, move='OK' if good else '、'.join(mv))
        ok &= e['good']; out.append(e)
    return dict(ok=bool(ok), cam=dict(dx=int(dx), dy=int(dy), moved=not cam_ok), discs=out, size=[int(A.shape[1]), int(A.shape[0])], tol_mm=TOL_MM)
def read(img): return np.asarray(Image.open(img).convert('RGB'))
def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--ref', action='store_true'); ap.add_argument('--image'); ap.add_argument('--kit', default=os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
    ap.add_argument('--ref-file'); ap.add_argument('--out'); a = ap.parse_args()
    for st in (sys.stdout, sys.stderr): st.reconfigure(encoding='utf-8', errors='replace')
    rf = a.ref_file or os.path.join(a.kit, 'config', 'stand_ref.json'); img = a.image or latest(a.kit); A = read(img)
    print(f'画像: {img}')
    if a.ref:
        try: R = make_ref(A, img, rf)
        except ValueError as e: sys.exit(f'{e}。画像を送ってください')
        print(f'基準を書いた: {rf}(見下ろす角 {math.degrees(math.asin(R["sin_a"])):.0f}°)')
        for k, d in R['discs'].items(): print(f'  {k:>3}° の台座: 横の中心 {d[0]:.1f}、下の縁 {d[1]:.1f} 画素、幅 {d[2]}・高さ {d[3]} 画素')
        return
    R, G = load_ref(rf)
    if R is None: sys.exit(f'基準が無い: {rf}。先に stand_ref.bat(--ref)で取る')
    r = analyze(A, R, G); c = r['cam']
    print(f'cam2 の動き: 横 {c["dx"]:+d}・縦 {c["dy"]:+d} 画素 → ' + ('動いた。cam2 を基準のときの置き場所に戻すか、基準を取り直す(台座のずれは当てにならない)' if c['moved'] else '動いていない'))
    im = Image.fromarray(A); dr = ImageDraw.Draw(im)
    for e in r['discs']:
        if e['now'] is None: print(f'  {e["rod"]:>3}° の台座: 見つからない'); continue
        print(f'  {e["rod"]:>3}° の台座: 横 {e["ex"]:+.1f} mm、奥行き {e["ey"]:+.1f} mm(+ = 画面の右・手前)→ ' + ('OK' if e['good'] else '動かす: ' + e['move']))
        for (x, y, w), col in ((e['ref'], (255, 60, 60)), (e['now'], (60, 255, 60))):
            dr.line([x - w / 2, y, x + w / 2, y], fill=col, width=2); dr.line([x, y - 15, x, y + 15], fill=col, width=2)
    out = a.out or os.path.join(a.kit, 'data', f'stand_check_{time.strftime("%Y%m%d_%H%M%S")}.png'); os.makedirs(os.path.dirname(out), exist_ok=True); im.save(out)
    print(('全部 OK(2 mm 以内)' if r['ok'] else 'まだ合っていない') + f'。赤 = 基準、緑 = 今: {out}')
    sys.exit(0 if r['ok'] else 1)
if __name__ == '__main__': main()
