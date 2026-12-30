# 運ぶコマ以外に当たっている手を数える(2026-12-04、PLAN.md「強化学習の 1」)。強化学習の罰の項の元
#  (i) 形のすき間: 腕・指の当たりの箱(config/arm_boxes.json、jaw_boxes.json)の表面の点(3 mm ごと)と、コマ(外径の円柱、高さ 46 mm)・棒(半径 4 mm、
#      台座の上 15〜140 mm)・台座(半径 40 mm、高さ 15 mm)との距離。中に入っていれば負(入った深さ)。0.1 秒ごと
#      数えるもの: other = 運ぶコマ以外のコマ、rod = 棒、base = 台座、tgt_pre = つかむ前の運ぶコマと腕(指以外)、tgt_post = 放したあとの置いたコマと指・腕、
#      carry = 持っている間の運ぶコマとほかのコマ(乗っているだけは 0 なので、−0.5 mm 未満 = 横からめり込んだものを当たりと数える)
#      tgt_post は、放したあと指が一度 1 mm 以上離れてからの最小(触れたまま開く所は数えない)
#  (ii) 動いた量(お手本だけ): /hanoi/ring_* で、運ぶコマ以外のコマが手の始めからいちばん動いた量(xy、mm)
#  コマの位置: お手本は rosbag。モデルは traces にほかのコマが無いので、手の並びから棒の中心・段の高さに置く(誤差 0〜3 mm)。運ぶコマはモデルも traces の値
#  2026-12-04: TRACE_RINGS=1 の trace(3 つのコマの位置の列がある)では、コマの位置を traces の値にする(強化学習の B)
#  使い方(pixi): python dbg_contact.py <出力 csv> <群>=<bag:glob | trace:glob> ...
import sys, glob, json, math, csv, os, numpy as np, xml.etree.ElementTree as ET
sys.path.insert(0, '/workspace/pick180/so101_gz'); import so101_kin as K
HERE = '/workspace/pick180/so101_gz'; DT = 0.1
PAN = np.array([0.0388353, 0.0]); R_ROD = 0.28; BASE_T = 0.015; H = 0.046; ROD_TOP = 0.140
RAD = {'ring_l': 0.0225, 'ring_m': 0.0185, 'ring_s': 0.015}; ANG = {'rod_m60': -60, 'rod_0': 0, 'rod_p60': 60}
def rod_xy(n): a = math.radians(ANG[n]); return PAN + R_ROD * np.array([math.cos(a), math.sin(a)])
def rname(a): return {'-60': 'rod_m60', '0': 'rod_0', '60': 'rod_p60'}[a]
# 当たりの箱(リンクの座標、中心と大きさ)→ 表面の点(3 mm ごと)
BOX = []
for b in json.load(open(f'{HERE}/config/jaw_boxes.json')): BOX.append((b[0], np.array(b[1]), np.array(b[2]), 'jaw'))
for b in json.load(open(f'{HERE}/config/arm_boxes.json')): BOX.append((b[0], np.array(b[1]), np.array(b[2]), 'arm:' + b[0]))
def surf(c, s, sp=0.003):
    n = [max(2, int(math.ceil(v / sp)) + 1) for v in s]; ax = [np.linspace(-v / 2, v / 2, k) for v, k in zip(s, n)]; P = []
    for d in range(3):
        o = [i for i in range(3) if i != d]; A, B = np.meshgrid(ax[o[0]], ax[o[1]], indexing='ij')
        for sg in (-1, 1):
            Q = np.zeros((A.size, 3)); Q[:, o[0]] = A.ravel(); Q[:, o[1]] = B.ravel(); Q[:, d] = sg * s[d] / 2; P.append(Q)
    return np.unique(np.round(np.concatenate(P) + c, 5), axis=0)
SURF = [surf(c, s) for _, c, s, _ in BOX]; BRAD = [float(np.linalg.norm(s) / 2) for _, _, s, _ in BOX]
root = ET.parse(K.URDF).getroot(); CHILD = {j.get('name'): j.find('child').get('link') for j in root.findall('joint')}
jg = [j for j in root.findall('joint') if j.get('name') == 'gripper'][0]
GO = np.eye(4); GO[:3, :3] = K.rpy(*[float(v) for v in jg.find('origin').get('rpy', '0 0 0').split()]); GO[:3, 3] = [float(v) for v in jg.find('origin').get('xyz').split()]
GAX = np.array([float(v) for v in jg.find('axis').get('xyz').split()])
def links(q, qg):
    T = np.eye(4); qd = dict(zip(K.ARM, q)); L = {}
    for name, typ, xyz, R, ax in K.CHAIN:
        A = np.eye(4); A[:3, :3] = R; A[:3, 3] = xyz; T = T @ A
        if typ == 'revolute': B = np.eye(4); B[:3, :3] = K.axis_rot(ax, qd[name]); T = T @ B
        L[CHILD[name]] = T.copy()
    B = np.eye(4); B[:3, :3] = K.axis_rot(GAX, qg); L['moving_jaw_so101_v1_link'] = L['gripper_link'] @ GO @ B
    return L
def cyl_d(P, xy, z0, z1, r):
    """点 P (n,3) と、縦の円柱(中心 xy、高さ z0〜z1、半径 r)の距離。中なら負(いちばん浅い面までの深さ)"""
    rho = np.hypot(P[:, 0] - xy[0], P[:, 1] - xy[1]); dr = rho - r; dz = np.maximum(z0 - P[:, 2], P[:, 2] - z1)
    out = np.hypot(np.maximum(dr, 0), np.maximum(dz, 0)); inside = (dr < 0) & (dz < 0)
    return np.where(inside, np.maximum(dr, dz), out)
def min_clear(L, obst, kinds):
    """obst: [(名前, xy, z0, z1, r)]。kinds: 'jaw' / 'arm' / 'all'。各障害物への最小のすき間[mm]と、その部品"""
    res = {}
    for name, xy, z0, z1, r in obst:
        best = (1e9, '')
        for (ln, c, s, kd), Ps, br in zip(BOX, SURF, BRAD):
            if kinds == 'jaw' and kd != 'jaw' or kinds == 'arm' and kd == 'jaw': continue
            T = L[ln]; cw = T[:3, :3] @ c + T[:3, 3]
            if cyl_d(cw[None], xy, z0, z1, r)[0] > br + 0.006: continue     # 遠い箱は飛ばす
            d = cyl_d(Ps @ T[:3, :3].T + T[:3, 3], xy, z0, z1, r).min()
            if d < best[0]: best = (d, kd if kd == 'jaw' else kd[4:])
        res[name] = (best[0] * 1000, best[1])
    return res
def hanoi(A, C):
    B = [r for r in ANG if r not in (A, C)][0]
    return [('ring_s', A, C), ('ring_m', A, B), ('ring_s', C, B), ('ring_l', A, C), ('ring_s', B, A), ('ring_m', B, C), ('ring_s', A, C)]
def stacks_before(A, C, mv):
    st = {r: [] for r in ANG}; st[A] = ['ring_l', 'ring_m', 'ring_s']
    for p, f, t in hanoi(A, C)[:mv - 1]: st[f].remove(p); st[t].append(p)
    return st
def analyze(t, Q, Gr, piece, src, dst, ringpos):
    """ringpos(i) → {コマ: (xy, z0)}(その時刻のコマの位置。運ぶコマを含む)"""
    gdeg = np.degrees(Gr); opened = np.maximum.accumulate(gdeg > 60); hold = opened & (gdeg < 50)
    held = np.maximum.accumulate(hold); post = held & ~hold & (gdeg > 60)
    pre = ~held
    rods = [(f'rod:{n}', rod_xy(n), BASE_T, ROD_TOP, 0.004) for n in ANG] + [(f'base:{n}', rod_xy(n), 0.0, BASE_T, 0.040) for n in ANG]
    out = {k: (1e9, '', -1.0) for k in ('other', 'rod', 'base', 'tgt_pre', 'tgt_post', 'carry')}
    def upd(k, d, part, tt):
        if d < out[k][0]: out[k] = (d, part, tt)
    sep = False   # 放したあと、指が置いたコマから一度 1 mm 以上離れたか(離れる前の、触れたままの開きは数えない)
    for i in range(len(t)):
        L = links(Q[i], Gr[i]); rp = ringpos(i)
        others = [(p, xy, z0, z0 + H, RAD[p]) for p, (xy, z0) in rp.items() if p != piece]
        for name, (d, part) in min_clear(L, others, 'all').items(): upd('other', d, f'{part}>{name}', t[i])
        for name, (d, part) in min_clear(L, rods, 'all').items(): upd('base' if name.startswith('base') else 'rod', d, f'{part}>{name}', t[i])
        xy, z0 = rp[piece]
        if pre[i]:
            for name, (d, part) in min_clear(L, [(piece, xy, z0, z0 + H, RAD[piece])], 'arm').items(): upd('tgt_pre', d, part, t[i])
        if post[i]:
            for name, (d, part) in min_clear(L, [(piece, xy, z0, z0 + H, RAD[piece])], 'all').items():
                if sep: upd('tgt_post', d, part, t[i])
                elif d > 1.0: sep = True
        if hold[i]:
            for p, oxy, oz0, oz1, orr in others:
                dz = max(oz0 - (z0 + H), z0 - oz1); dh = np.hypot(*(np.asarray(xy) - oxy)) - RAD[piece] - orr
                d = (max(dz, dh) if (dz < 0 and dh < 0) else math.hypot(max(dz, 0), max(dh, 0))) * 1000; upd('carry', d, f'{piece}>{p}', t[i])   # 乗っているだけ(dz=0)は 0。当たりは -0.5 未満で数える
    return out
def read_bag(d):
    from rosbags.rosbag2 import Reader
    from rosbags.serde import deserialize_cdr
    m = json.load(open(os.path.join(d, 'meta.json'))); J = []; RG = {n: [] for n in RAD}
    with Reader(d) as rd:
        for c, ts, raw in rd.messages(connections=[c for c in rd.connections if c.topic in ['/joint_states'] + [f'/hanoi/{n}' for n in RAD]]):
            x = deserialize_cdr(raw, c.msgtype)
            if c.topic == '/joint_states': dd = dict(zip(x.name, x.position)); J.append((ts / 1e9, [dd[k] for k in K.ARM], dd['gripper']))
            else: RG[c.topic.split('/')[-1]].append((ts / 1e9, x.point.x, x.point.y, x.point.z))
    J.sort(); t0 = J[0][0]; tj = np.array([a[0] for a in J]) - t0; tu = np.arange(0, tj[-1], DT)
    Q = np.stack([np.interp(tu, tj, [a[1][k] for a in J]) for k in range(5)], 1); Gr = np.interp(tu, tj, [a[2] for a in J])
    RI = {}
    for n, v in RG.items():
        v = np.array(sorted(v)); RI[n] = np.stack([np.interp(tu, v[:, 0] - t0, v[:, k]) for k in (1, 2, 3)], 1)
    moved = {n: float(np.hypot(*(RI[n][:, :2] - RI[n][0, :2]).T).max() * 1000) for n in RAD if n != m['piece']}
    movedz = {n: float(np.abs(RI[n][:, 2] - RI[n][0, 2]).max() * 1000) for n in RAD if n != m['piece']}
    rp = lambda i: {n: (RI[n][i, :2], RI[n][i, 2]) for n in RAD}
    # 放したあと(ハンドが 60° を越えてから)、置いたコマが動いた量
    gd = np.degrees(Gr); op = np.maximum.accumulate(gd > 60); hd = op & (gd < 50); he = np.maximum.accumulate(hd); po = np.where(he & ~hd & (gd > 60))[0]
    pm = float(np.hypot(*(RI[m['piece']][po, :2] - RI[m['piece']][po[0], :2]).T).max() * 1000) if len(po) else np.nan
    moved['_post_target'] = pm
    return tu, Q, Gr, m['piece'], m['from_rod'], m['to_rod'], rp, moved, movedz
def read_trace(f):
    R = list(csv.DictReader(open(f)))[::2]; mv = int(f.rsplit('_move', 1)[1].split('.')[0])
    a, b = os.path.basename(os.path.dirname(f)).rsplit('_', 2)[-2:]; A, C = rname(a), rname(b)
    piece, src, dst = hanoi(A, C)[mv - 1]; st = stacks_before(A, C, mv)
    fixed = {p: (rod_xy(r), BASE_T + st[r].index(p) * H) for r in st for p in st[r] if p != piece}
    t = np.array([float(r['t']) for r in R]); Q = np.array([[float(r[k]) for k in K.ARM] for r in R]); Gr = np.array([float(r['gripper']) for r in R])
    pc = [(PAN + float(r['piece_r']) * np.array([math.cos(float(r['piece_th'])), math.sin(float(r['piece_th']))]), float(r['piece_z'])) for r in R]
    rp = lambda i: dict(fixed, **{piece: pc[i]})
    if 'ring_s_x' in R[0]:   # 2026-12-04 強化学習の B: TRACE_RINGS=1 の trace は 3 つのコマの本当の位置を使う(運ぶコマも、雑音を入れる前の値)
        RP = [{n: (np.array([float(r[f'{n}_x']), float(r[f'{n}_y'])]), float(r[f'{n}_z'])) for n in RAD} for r in R]
        rp = lambda i: RP[i]
    return t, Q, Gr, piece, src, dst, rp, None, None
out = sys.argv[1]; rows = []
for arg in sys.argv[2:]:
    grp, spec = arg.split('=', 1); kind, pat = spec.split(':', 1)
    srcs = sorted(d for d in glob.glob(pat) if os.path.exists(os.path.join(d, 'meta.json'))) if kind == 'bag' else sorted(f for d in glob.glob(pat) for f in glob.glob(f'{d}/trial*_move*.csv'))
    for s in srcs:
        try: t, Q, Gr, piece, src, dst, rp, moved, movedz = read_bag(s) if kind == 'bag' else read_trace(s)
        except Exception as e: print(f'so101 読めない {s}: {e!r}', flush=True); continue
        o = analyze(t, Q, Gr, piece, src, dst, rp)
        mvn = int(s.split('_m')[-1]) if kind == 'bag' else int(s.rsplit('_move', 1)[1].split('.')[0])
        row = dict(group=grp, src=s, move=mvn, piece=piece)
        for k, (d, part, tt) in o.items(): row[f'{k}_mm'] = round(d, 2) if d < 1e8 else ''; row[f'{k}_part'] = part; row[f'{k}_t'] = round(tt, 2)
        if moved:
            pm = moved.pop('_post_target'); row['moved_xy_max'] = round(max(moved.values()), 2); row['moved_xy_ring'] = max(moved, key=moved.get); row['moved_z_max'] = round(max(movedz.values()), 2); row['post_target_moved'] = round(pm, 2)
        rows.append(row)
    print(f'so101 {grp}: {sum(r["group"] == grp for r in rows)} 手', flush=True)
keys = list(dict.fromkeys(k for r in rows for k in r))
with open(out, 'w', newline='') as f: w = csv.DictWriter(f, keys); w.writeheader(); [w.writerow(r) for r in rows]
for grp in dict.fromkeys(r['group'] for r in rows):
    S = [r for r in rows if r['group'] == grp]; n = len(S); print(f'so101 == {grp}({n} 手)')
    for k, lab in [('other', 'ほかのコマ'), ('rod', '棒'), ('base', '台座'), ('tgt_pre', 'つかむ前の運ぶコマ(腕)'), ('tgt_post', '放したあとの置いたコマ'), ('carry', '持ったコマとほかのコマ')]:
        v = np.array([r[f'{k}_mm'] for r in S if r[f'{k}_mm'] != ''], float)
        if not len(v): print(f'so101   {lab}: なし'); continue
        th = -0.5 if k == 'carry' else 0.0
        hit = [r for r in S if r[f'{k}_mm'] != '' and r[f'{k}_mm'] <= th]; near = sum(1 for x in v if th < x <= 3)
        parts = {}
        for r in hit: parts[r[f'{k}_part']] = parts.get(r[f'{k}_part'], 0) + 1
        mvs = {}
        for r in hit: mvs[r['move']] = mvs.get(r['move'], 0) + 1
        h1 = sum(1 for x in v if x <= -1.0)
        print(f'so101   {lab:<14s} ≤−1mm {h1:3d}  当たり(≤0) {len(hit):3d}/{len(v)}  近い(0〜3) {near:3d}  最小 {v.min():+.1f} mm  中央 {np.median(v):.1f}  手 {dict(sorted(mvs.items()))}  部品 {dict(sorted(parts.items(), key=lambda x: -x[1])[:4])}')
    if 'moved_xy_max' in S[0]:
        v = np.array([r['moved_xy_max'] for r in S], float); mvs = {}
        for r in S:
            if r['moved_xy_max'] >= 1: mvs[r['move']] = mvs.get(r['move'], 0) + 1
        pv = np.array([r['post_target_moved'] for r in S], float); print(f'so101   放したあと置いたコマが動いた量 ≥0.5 mm {int((pv >= 0.5).sum())}/{n}、≥1 mm {int((pv >= 1).sum())}、最大 {np.nanmax(pv):.2f} mm')
        print(f'so101   ほかのコマの動いた量(xy) ≥1 mm {int((v >= 1).sum())}/{n}、≥3 mm {int((v >= 3).sum())}、≥7 mm {int((v >= 7).sum())}、最大 {v.max():.1f} mm  手 {dict(sorted(mvs.items()))}')
