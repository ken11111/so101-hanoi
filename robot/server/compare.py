#!/usr/bin/env python3
"""シミュレーションのデモと、腕の記録の差を調べる。腕には触らない。仕様は docs/差分分析.md
  python server/compare.py <記録のフォルダ> <何番目の手か> <デモのフォルダ models/g3g/sim_ref> [出力.json]"""
import csv, json, math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from safety import JOINTS
JP = ['土台', '肩', 'ひじ', '手首の曲げ', '手首の回転', 'ハンド']; N = 120; MARGIN = 3.0; OUT_SEC = 0.3
TAUS = np.r_[np.arange(.02, .2, .01), np.arange(.2, 1.01, .02)]
# ---- 重さ(so101_gz/so101_grav.py と同じ式。質量と重心は dyn.json)
def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])
def _rot(a, t):
    a = np.asarray(a, float) / np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]]); return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K
def _T(xyz, R): A = np.eye(4); A[:3, :3] = R; A[:3, 3] = xyz; return A
with open(os.path.join(HERE, 'dyn.json'), encoding='utf-8') as _f: DYN = json.load(_f)
def links(deg):
    """関節の角度(度)6 個 → 部品の名前ごとの位置と向き(4×4)、関節の点と軸"""
    L = {'base_link': np.eye(4)}; J = {}; q = dict(zip(JOINTS, np.radians(deg)))
    for j in DYN['joints']:
        T = L[j['parent']] @ _T(j['xyz'], _rpy(*j['rpy']))
        if j['axis']: J[j['name']] = (T[:3, 3].copy(), T[:3, :3] @ np.array(j['axis'])); T = T @ _T([0, 0, 0], _rot(j['axis'], q[j['name']]))
        L[j['child']] = T
    return L, J
def tau_g(deg):
    """重さを支えるのに要るトルク[Nm](腕 5 関節)"""
    L, J = links(deg); t = np.zeros(5)
    for b, kmax in (('shoulder_link', 0), ('upper_arm_link', 1), ('lower_arm_link', 2), ('wrist_link', 3), ('gripper_link', 4), ('moving_jaw_so101_v1_link', 4)):
        m, c = DYN['mass'][b]; c = L[b][:3, :3] @ np.array(c) + L[b][:3, 3]
        for k in range(kmax + 1): p, z = J[JOINTS[k]]; t[k] += z @ np.cross(c - p, [0, 0, m * 9.81])
    return t
# ---- 腕のくせ
def lagged(t, x, taus, x0):
    """x を 1 次遅れに通す。taus ごとの列を返す(len(t) × len(taus) × 関節)"""
    out = np.empty((len(t), len(taus), x.shape[1])); y = np.repeat(x0[None], len(taus), 0); out[0] = y
    for n in range(1, len(t)): y = y + (1 - np.exp(-(t[n] - t[n - 1]) / taus))[:, None] * (x[n - 1] - y); out[n] = y
    return out
def arm_fit(t, cmd, act, grav=True):
    """関節ごとの 時定数・むだ時間・ずれ・たれ。t は秒、角度は度"""
    n = len(t); pre = t[0] - 1.0
    tg = np.array([tau_g(a) for a in act[:: max(1, n // 400)]]); ti = t[:: max(1, n // 400)]; TG = np.stack([np.interp(t, ti, tg[:, k]) for k in range(5)], 1)
    best = [None] * 5; skip = np.searchsorted(t, t[0] + 1.0)
    if n - skip < 50: raise ValueError('記録が短すぎる')
    for d in np.arange(0, .201, .02):
        c = np.stack([np.interp(t - d, t, cmd[:, k], left=cmd[0, k]) for k in range(5)], 1); Y = lagged(t, c, TAUS, act[0, :5])
        for k in range(5):
            for g in ((True, False) if grav and k in (1, 2, 3) else (False,)):
                A = np.c_[np.ones(n - skip), -np.degrees(TG[skip:, k])] if g else np.ones((n - skip, 1)); R = act[skip:, k][:, None] - Y[skip:, :, k]; P = np.linalg.pinv(A) @ R
                if g: P[1] = np.maximum(P[1], 0); P[0] = (R - A[:, 1:2] * P[1]).mean(0)      # たれは下向きだけ
                rms = np.sqrt(((R - A @ P) ** 2).mean(0)); i = int(rms.argmin()); b = best[k] or {}; r = dict(tau=float(TAUS[i]), delay=round(float(d), 2), offset=float(P[0, i]), rms=float(rms[i]), invK=float(P[1, i]) if g else 0.0)
                if g not in b or r['rms'] < b[g]['rms']: b[g] = r
                best[k] = b
    out = []
    for k in range(5):
        b = best[k]; r = b[False]
        if True in b and b[True]['rms'] < b[False]['rms'] - .03: r = b[True]      # 重さを入れて 0.03° より良くなるときだけ、たれとみなす
        mv = float(np.ptp(cmd[:, k])); out.append(dict(tau=round(r['tau'], 2), delay=r['delay'], total=round(r['tau'] + r['delay'], 2), offset=round(r['offset'], 2), K=round(1 / r['invK'], 1) if r['invK'] > 1e-4 else None, rms=round(r['rms'], 2), moved=round(mv, 1), ok=mv >= 5.0))
    return out
# ---- 時間をそろえる
def events(t, grip):
    """つかむ・放すの時点(番号)。見つからなければ None"""
    o = np.flatnonzero(grip > 60)
    if not len(o): return None
    c = np.flatnonzero(grip[o[0]:] < 50)
    if not len(c): return None
    a = o[0] + c[0]; r = np.flatnonzero(grip[a:] > 60)
    return (a, a + r[0]) if len(r) and a > 1 and a + r[0] < len(t) - 2 else None
def warp(t, ev): e = [t[0], t[ev[0]], t[ev[1]], t[-1]]; return np.concatenate([np.linspace(e[i], e[i + 1], N, endpoint=i == 2) for i in range(3)])
def resample(t, x, tt): return np.stack([np.interp(tt, t, x[:, k]) for k in range(x.shape[1])], 1)
def outside(real, lo, hi, tt):
    """幅から外れた割合・最大・0.3 秒以上続いた最初の時点"""
    out = []; e = np.maximum(np.maximum(lo - MARGIN - real, real - hi - MARGIN), 0); dt = np.gradient(tt)
    for k in range(6):
        b = e[:, k] > 0; first = None; run = 0.0
        for n in range(len(tt)):
            run = run + dt[n] if b[n] else 0.0
            if run >= OUT_SEC: first = float(tt[n] - run); break
        out.append(dict(pct=round(float((b * dt).sum() / dt.sum() * 100), 1), max=round(float(e[:, k].max()), 1), first=None if first is None else round(max(first, 0.0), 1)))
    return out
# ---- 読む
def load_sim(f):
    with open(f) as g: r = list(csv.reader(g))[1:]
    x = np.array([[float(v) for v in q[:19]] for q in r if len(q) >= 19]); return x[:, 0], np.degrees(x[:, 13:19]), np.degrees(x[:, 1:7])
def load_real(d, k):
    with open(os.path.join(d, 'episodes.csv'), encoding='utf-8') as g: ep = list(csv.DictReader(g))
    if not 1 <= k <= len(ep): raise ValueError(f'手の番号が違う(この記録には {len(ep)} 手)')
    e = ep[k - 1]; a, b = float(e['start_unix']), float(e['end_unix']); T, C, A, M = [], [], [], []
    with open(os.path.join(d, 'motor.csv'), encoding='utf-8') as g:
        for r in csv.DictReader(g):
            try: u = float(r['unix'])
            except (TypeError, ValueError): continue
            if u < a or u > b + .3: continue
            try: c = [float(r['cmd_' + j]) for j in JOINTS]; p = [float(r['present_' + j]) for j in JOINTS]
            except (TypeError, ValueError): continue
            if r['state'] == 'STOPPED': break
            T.append(float(r['mono'])); C.append(c); A.append(p); M.append([float(r['model_' + j] or 'nan') for j in JOINTS])
    if len(T) < 100: raise ValueError('この手の記録が短すぎる(2 秒未満)')
    T = np.array(T); g = np.diff(T); return e, T - T[0], np.array(C), np.array(A), np.array(M), float(g.max())
def ref_for(refdir, piece, src, dst, sl, dl):
    """同じ手のデモ。段が違うものしかなければ、いちばん近いもの"""
    c = []
    for f in os.listdir(refdir):
        p = f[:-5].rsplit('_', 4)
        if len(p) == 5 and p[0] == piece and (int(p[1]), int(p[2])) == (src, dst): c.append((abs(int(p[3]) - sl) + abs(int(p[4]) - dl), f))
    if not c: raise ValueError('同じ手のデモがない')
    n, f = min(c)
    with open(os.path.join(refdir, f), encoding='utf-8') as g: return json.load(g), n == 0, f[:-5]
def compare(d, k, refdir):
    e, t, cmd, act, mod, gap = load_real(d, k); ref, same, name = ref_for(refdir, e['piece'], int(e['src']), int(e['dst']), int(e['src_level']), int(e['dst_level']))
    note = []; dry = e['mode'] == 'dry'; ev = events(t, act[:, 5]); sg = ref['seg']
    if ev: tt = warp(t, ev); med, lo, hi, sc = [np.array(ref[x]) for x in ('med', 'lo', 'hi', 'cmd')]
    else:
        note.append('つかむ・放すの両方がそろっていないので、始めからの秒で並べた'); st = np.concatenate([np.linspace(sum(sg[:i]), sum(sg[:i + 1]), N, endpoint=i == 2) for i in range(3)]); tt = np.linspace(0, min(t[-1], st[-1]), 3 * N); med, lo, hi, sc = [resample(st, np.array(ref[x]), tt) for x in ('med', 'lo', 'hi', 'cmd')]
    real = resample(t, act, tt); rc = resample(t, cmd, tt); out = outside(real, lo, hi, tt)
    if not same: note.append(f'コマの段が違うデモ({name})と比べた。縦の動き(肩・ひじ・手首の曲げ)の差は、段の違いを含む')
    if gap > .1: note.append(f'記録に最大 {gap:.2f} 秒の空きがある')
    if dry: note.append('試し(腕は動いていない)の記録。腕のくせは求められない')
    fit = None if dry else arm_fit(t, cmd, act); sf = ref['fit']; find = []
    if fit:
        g = [f for f in fit if f['ok']]
        if g:
            a = float(np.median([f['total'] for f in g])); b = float(np.median([f['total'] for f in sf])); find.append(f'指令からの遅れは約 {a:.2f} 秒(シミュレーションは {b:.2f} 秒)。' + ('腕のほうが速いので、動く途中はデモの幅から外れやすい' if a < b - .15 else '腕のほうが遅い' if a > b + .15 else 'ほぼ同じ'))
        for j, f in zip(JP, fit):
            if f['ok'] and abs(f['offset']) >= 1: find.append(f'{j}: いつも {f["offset"]:+.1f}° ずれている → 0° のずれを疑う')
            if f['ok'] and f['K']: find.append(f'{j}: 重さでの下がりが見える(K = 約 {f["K"]:.0f} Nm/rad)')
            if f['ok'] and f['rms'] > 2: find.append(f'{j}: 遅れとずれだけでは説明できない動きがある(残り {f["rms"]:.1f}°)→ 当たりや速さの制限を疑う')
        if len(g) < 5: find.append('動きが 5° より小さい関節は、くせを求めていない')
    o = [(x['first'], j) for j, x in zip(JP, out) if x['first'] is not None]
    if ev: o2 = [(f, j) for f, j in o]; ph = lambda f: 'つかむ前' if f < tt[N] else '運ぶ間' if f < tt[2 * N] else '放したあと'
    else: o2, ph = o, lambda f: f'始めから {f:.1f} 秒'
    if o2: f, j = min(o2); find.append(f'最初に幅を外れたのは {j}({ph(f)}、{f:.1f} 秒)')
    else: find.append('どの関節も、シミュレーションの幅から外れていない')
    if ev and abs(t[-1] - sum(sg)) > 2: find.append(f'1 手の時間は {t[-1]:.1f} 秒(シミュレーションは {sum(sg):.1f} 秒)')
    r2 = lambda x: np.round(x, 2).tolist()
    return dict(title=f'{dict(ring_s="小", ring_m="中", ring_l="大")[e["piece"]]} {e["src"]}° → {e["dst"]}°({dict(dry="試し", one="1 手", seven="7 手", replay="指令を送る").get(e["mode"], e["mode"])})', mode=e['mode'], ref=name, ref_n=ref['n'], same=same, note=note, find=find, t=r2(tt), events=[round(float(t[i]), 2) for i in ev] if ev else [], joints=[dict(name=JP[i], real=r2(real[:, i]), cmd=r2(rc[:, i]), med=r2(med[:, i]), lo=r2(lo[:, i]), hi=r2(hi[:, i]), simcmd=r2(sc[:, i]), out=out[i], fit=fit[i] if fit and i < 5 else None, simfit=sf[i] if i < 5 else None) for i in range(6)])
def main():
    sys.stdout.reconfigure(encoding='utf-8'); d, k, ref = sys.argv[1], int(sys.argv[2]), sys.argv[3]; out = sys.argv[4] if len(sys.argv) > 4 else os.path.join(d, f'compare_{k}.json')
    try: r = compare(d, k, ref)
    except (ValueError, OSError, KeyError) as e: print(f'比べられない: {e}'); sys.exit(1)
    with open(out + '.tmp', 'w', encoding='utf-8') as f: json.dump(r, f, ensure_ascii=False)
    os.replace(out + '.tmp', out)
    print(r['title'], 'デモ', r['ref'], r['ref_n'], '回'); [print('注意:', x) for x in r['note']]; [print('・', x) for x in r['find']]
    for j in r['joints']: print(j['name'], '外れ', j['out'], 'くせ', j['fit'])
if __name__ == '__main__': main()
