# /// script
# requires-python = ">=3.10"
# dependencies = ["manifold3d>=3", "numpy", "trimesh", "shapely", "networkx", "scipy", "rtree"]
# ///
"""当て板の確かめ(T1b、2026-12-13)。印刷の向きの STL(out/)と out/placement.json だけを読んで調べる。
  使い方: uv run --script check_all.py      結果: 画面と check/check_all.txt
  調べること(-60°・0°・60° の全部):
    1 印刷の向きで宙に浮く下向きの面(橋渡しの幅つき)  2 枠を前(+x)へずらしたときに土台に当たるか
    3 枠を回る軸のまわりに回せる角度(止めつき)と、つなぎ目の遊び → 台座での誤差
    4 部品の重なり  5 塊の数  6 ねじ穴 12 か所  7 台座の中心  8 土台とのすき間  9 輪の内側の段
    10 段の当たりのすき間  11 高さ  12 A_fit_test が直す前と同じ形か  13 ほぞ穴のまわりの壁の厚さ
"""
import json, math, os, hashlib, itertools
import numpy as np, trimesh
from shapely.geometry import Polygon, Point, LineString, box
from shapely.ops import unary_union
from shapely import affinity
from manifold3d import Manifold, Mesh

H = os.path.dirname(os.path.abspath(__file__)); O = os.path.join(H, 'out')
BASE_STL = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../simulation/pick180/so101_gz/assets/base_so101_v2.stl')
BAK_FIT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out/A_fit_test.stl')
# 設計の値(make_stand_guide.py と同じ。ここでは「期待する値」として使う)
R_ROD, ANGS, T, T_LO, CB_H, NUT_H, BOLT_L = 280.0, (-60.0, 0.0, 60.0), 7.0, 4.3, 3.3, 2.4, 6.0
R_LAP_A, R_LAP_C = (50.0, 90.0), (195.6, 235.6)
lines = []
def say(s=''): print(s); lines.append(s)

# ------------------------------------------------------------------ 読み込み
P = json.load(open(os.path.join(O, 'placement.json')))
printed = {k: trimesh.load(os.path.join(O, v['file'])) for k, v in P.items()}
inst = []      # (名前, 組んだ形の trimesh)
for k, v in P.items():
    for i, M in enumerate(v['transforms']):
        t = printed[k].copy(); t.apply_transform(np.array(M))
        nm = k if len(v['transforms']) == 1 else f'{k}{ANGS[i]:+.0f}'
        inst.append((nm, t))
part = dict(inst)
Tb = trimesh.transformations.euler_matrix(1.5708, 0, 1.5708, 'sxyz'); Tb[:3, 3] = [-0.00636471, 0, -0.0024]
bm = trimesh.load(BASE_STL); bm.apply_transform(Tb); bm.apply_scale(1000); bm.apply_translation([-38.8353, 0, 0])
base = Polygon(max((Polygon(e[:, :2]) for e in bm.section(plane_origin=[0, 0, 2], plane_normal=[0, 0, 1]).discrete), key=lambda p: p.area).exterior)
def sec(m, z):     # 水平の切り口(偶奇で塗る)
    s = m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1]); Pp = Polygon()
    if s is None: return Pp
    for e in s.discrete: Pp = Pp.symmetric_difference(Polygon(e[:, :2]).buffer(0))
    return Pp.buffer(0)
A1 = sec(part['A'], 1.0); DL1 = sec(part['D_L'], 1.0); DR1 = sec(part['D_R'], 1.0); D1 = unary_union([DL1, DR1])

# ------------------------------------------------------------------ 1 宙に浮く下向きの面
say('## 1 印刷の向きで、机(ベッド)より上にある下向きの面')
say('| 部品 | 下向きの面(z>0.05)の数 | 面積 mm² | いちばん広い橋渡しの幅 mm | 45° より寝た斜面 mm² | 判定 |'); say('|---|---|---|---|---|---|')
ok1 = True
for fn in sorted(f for f in os.listdir(O) if f.endswith('.stl') and f != 'assembly.stl'):
    m = trimesh.load(os.path.join(O, fn)); n = m.face_normals; c = m.triangles_center; a = m.area_faces
    down = np.where((n[:, 2] < -0.7) & (c[:, 2] > 0.05))[0]
    steep = a[(n[:, 2] < -0.7) & (n[:, 2] > -0.99) & (c[:, 2] > 0.05)].sum()
    regs, spans = [], []
    if len(down):
        adj = m.face_adjacency; s = set(down.tolist()); e = [p for p in adj if p[0] in s and p[1] in s]
        comps = trimesh.graph.connected_components(e, nodes=down, min_len=1)
        for cp in comps:
            poly = unary_union([Polygon(tri[:, :2]).buffer(1e-4) for tri in m.triangles[cp]])
            filled = unary_union([Polygon(g.exterior) for g in getattr(poly, 'geoms', [poly])])
            r = filled.minimum_rotated_rectangle; xy = np.array(r.exterior.coords)
            sides = [np.linalg.norm(xy[i + 1] - xy[i]) for i in range(2)]; spans.append(min(sides)); regs.append(cp)
    span = max(spans) if spans else 0.0; good = span <= 10.0 and steep < 1e-6
    ok1 &= good
    say(f'| {fn} | {len(regs)} | {a[down].sum():.1f} | {span:.2f} | {steep:.1f} | {"OK" if good else "NG"} |')

# ------------------------------------------------------------------ 2 前へ(+x)ずらす
say('\n## 2 枠を前(+x)へずらしたとき')
def first_hit(Pm, dirx=1.0, diry=0.0, hi=40.0, obst=base, step=0.05):
    """Pm を (dirx, diry) の向きへ少しずつずらし、obst と初めて交わる距離。hi まで交わらなければ None"""
    hit = lambda d: affinity.translate(Pm, dirx * d, diry * d).intersection(obst).area > 1e-6
    if hit(0.0): return 0.0
    prev = 0.0
    for d in np.arange(step, hi + 1e-9, step):
        if hit(d):
            lo_, hi_ = prev, d
            for _ in range(30):
                mid = (lo_ + hi_) / 2
                if hit(mid): hi_ = mid
                else: lo_ = mid
            return hi_
        prev = d
    return None
fA = first_hit(A1); say(f'- A だけ(止めなし): +x へ 40 mm までずらしても土台に当たらない = {fA is None}')
fDL = first_hit(DL1); fDR = first_hit(DR1)
# ほぞの遊び: A を +x へずらしたとき、A が D を引っ張り始めるまで(D を -x へずらして A に当たるまで)
pL = first_hit(DL1, -1, 0, 5.0, A1); pR = first_hit(DR1, -1, 0, 5.0, A1)
dx_hit = min(fDL + pL, fDR + pR)
say(f'- D が土台に当たるまで: 左 {fDL:.3f} mm、右 {fDR:.3f} mm。ほぞの遊び(x): 左 {pL:.3f}、右 {pR:.3f} mm')
say(f'- A を +x へずらして D 経由で土台に当たるまで: {dx_hit:.3f} mm')
ok2 = dx_hit < 1.0
for d in (0.5, 1.0):
    hitL = affinity.translate(DL1, max(0, d - pL), 0).intersection(base).area; hitR = affinity.translate(DR1, max(0, d - pR), 0).intersection(base).area
    say(f'  - A を {d} mm ずらす(D はほぞの遊びの分だけ遅れて動く): D と土台の交わり 左 {hitL:.3f} mm²、右 {hitR:.3f} mm²')
back = first_hit(A1, -1, 0, 5.0); yl = first_hit(A1, 0, 1, 5.0); yr = first_hit(A1, 0, -1, 5.0)
say(f'- 参考: A は後ろ(-x)へ {back:.3f} mm、左(+y)へ {yl:.3f}、右(-y)へ {yr:.3f} mm で土台に当たる')

# ------------------------------------------------------------------ 3 回る軸のまわりの回転
say('\n## 3 枠を回る軸のまわりに回せる角度(すき間の中で、ずらしも許す)')
Asimp = A1.simplify(0.02);
def free_rot(polys, th, dxs, dys):
    R = [affinity.rotate(p, th, origin=(0, 0)) for p in polys]
    for dx in dxs:
        for dy in dys:
            if all(affinity.translate(r, dx, dy).intersection(base).area < 1e-5 for r in R): return True
    return False
def max_rot(polys, dxs, dys, sign=1):
    lo_, hi_ = 0.0, 3.0
    for _ in range(14):
        mid = (lo_ + hi_) / 2
        if free_rot(polys, sign * mid, dxs, dys): lo_ = mid
        else: hi_ = mid
    return lo_
grid_y = np.arange(-0.45, 0.451, 0.025)
cases = [('A だけ、後ろへ押し当てたまま(dx ≤ 0)', [Asimp], np.arange(-0.45, 0.001, 0.025)),
         ('A だけ、前へ 0.8 mm まで浮く(直す前の見直しと同じ条件)', [Asimp], np.arange(-0.45, 0.801, 0.025)),
         ('A + D(D は設計の位置で A と一体)', [Asimp, D1.simplify(0.02)], np.arange(-0.45, 1.001, 0.025)),
         ('A + D(D はほぞの遊び 0.15 mm の分、土台から離れうる)', [Asimp, D1.buffer(-0.15, join_style=2).simplify(0.02)], np.arange(-0.45, 1.001, 0.025))]
rot_res = {}
for name, polys, dxs in cases:
    th = min(max_rot(polys, dxs, grid_y, 1), max_rot(polys, dxs, grid_y, -1)); rot_res[name] = th
    say(f'- {name}: ±{th:.2f}°(台座 280 mm で ±{R_ROD * math.radians(th):.2f} mm)')
TH_A = rot_res['A + D(D はほぞの遊び 0.15 mm の分、土台から離れうる)']

# つなぎ目の遊び: 上の部品(B)を下の部品(A・C)に対して回す・ずらす。突起の高さ(z = T_LO + 0.5)の切り口で調べる
say('\n### つなぎ目の遊び(突起と溝。B を A・C に対して動かす。0° の腕で)')
zk = T_LO + 0.5
def joint_play(lower, upper, center):
    Lp = sec(lower, zk).simplify(0.005); Up = sec(upper, zk).simplify(0.005)
    res = {}
    for nm, (dx, dy) in (('+長さ', (1, 0)), ('-長さ', (-1, 0)), ('+横', (0, 1)), ('-横', (0, -1))):
        res[nm] = first_hit(Up, dx, dy, 3.0, Lp)
    def free(th):
        r = affinity.rotate(Up, th, origin=center)
        return any(affinity.translate(r, dx, dy).intersection(Lp).area < 1e-6 for dx in np.arange(-0.12, 0.121, 0.02) for dy in np.arange(-0.12, 0.121, 0.02))
    lo_, hi_ = 0.0, 2.0
    for _ in range(14):
        mid = (lo_ + hi_) / 2
        if free(mid) and free(-mid): lo_ = mid
        else: hi_ = mid
    res['回転'] = lo_; return res
jAB = joint_play(part['A'], part['B+0'], ((R_LAP_A[0] + R_LAP_A[1]) / 2, 0))
jBC = joint_play(part['C+0'], part['B+0'], ((R_LAP_C[0] + R_LAP_C[1]) / 2, 0))
for nm, j in (('A–B', jAB), ('B–C', jBC)):
    say(f'- {nm}: 長さの向き +{j["+長さ"]:.3f} / -{j["-長さ"]:.3f} mm、横 +{j["+横"]:.3f} / -{j["-横"]:.3f} mm、回転 ±{j["回転"]:.3f}°')

# ------------------------------------------------------------------ 4 重なり、5 塊
say('\n## 4 部品の重なり(組んだ形、すべての組)')
def to_mf(t): return Manifold(Mesh(vert_properties=np.asarray(t.vertices, dtype=np.float32), tri_verts=np.asarray(t.faces, dtype=np.uint32)))
mf = {n: to_mf(t) for n, t in inst}
worst = 0.0; worst_pair = None
for (n1, m1), (n2, m2) in itertools.combinations(mf.items(), 2):
    v = (m1 ^ m2).volume()      # manifold3d の ^ は交わり
    if v > worst: worst, worst_pair = v, (n1, n2)
say(f'- 部品 {len(mf)} 個、{len(mf) * (len(mf) - 1) // 2} 組。いちばん大きい交わりの体積: {worst:.6f} mm³ {worst_pair or ""}')
ok4 = worst < 1e-3
say('\n## 5 塊の数(印刷の STL)')
ok5 = True
for fn in sorted(f for f in os.listdir(O) if f.endswith('.stl') and f != 'assembly.stl'):
    m = trimesh.load(os.path.join(O, fn)); n = len(m.split(only_watertight=False)); ok5 &= (n == 1 and m.is_watertight)
    say(f'- {fn}: 塊 {n}、水密 {m.is_watertight}、体積 {m.volume:.0f} mm³')

# ------------------------------------------------------------------ 6 ねじ穴
say('\n## 6 ねじ穴(上下で合うか、頭のくぼみ、ナットの座)')
def bolt_pts(r_lap, a):
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    return [(r * ca + 10 * -sa, r * sa + 10 * ca) for r in (r_lap[0] + 10, r_lap[0] + 30)]
holes_ok = 0; nh = 0
for a in ANGS:
    for r_lap, low in ((R_LAP_A, 'A'), (R_LAP_C, f'C{a:+.0f}')):
        for (x, y) in bolt_pts(r_lap, a):
            nh += 1
            q = np.array([[x + 1.5 * math.cos(t), y + 1.5 * math.sin(t), z] for t in np.linspace(0, 2 * math.pi, 12, endpoint=False) for z in np.arange(-0.5, 12, 0.25)] + [[x, y, z] for z in np.arange(-0.5, 12, 0.25)])
            clear = not any(m.contains(q).any() for _, m in inst)
            lo, up = part[low], part[f'B{a:+.0f}']
            r3 = [[x + 3.0 * math.cos(t), y + 3.0 * math.sin(t)] for t in np.linspace(0, 2 * math.pi, 8, endpoint=False)]
            cb = (not lo.contains([[*p, CB_H - 0.1] for p in r3]).any()) and lo.contains([[*p, CB_H + 0.1] for p in r3]).all()
            seat = up.contains([[*p, T - 0.1] for p in r3]).all() and not any(m.contains([[*p, T + 0.1] for p in r3]).any() for _, m in inst)
            holes_ok += clear and cb and seat
            if not (clear and cb and seat): say(f'  NG: {a:+.0f}° {low} ({x:.1f}, {y:.1f}) 通り {clear} くぼみ {cb} 座 {seat}')
say(f'- {holes_ok} / {nh} か所が合格(半径 1.5 mm の中に部品なし、下の部品のくぼみの深さ {CB_H} mm、B の上 z = {T} にナットの座)')
ok6 = holes_ok == nh == 12

# ------------------------------------------------------------------ 7 台座の中心
say('\n## 7 台座の中心(輪の内側に円を当てはめる、z = 1。切り欠きより下で輪が閉じている高さ)')
ok7 = True
for a in ANGS:
    s = sec(part[f'C{a:+.0f}'], 1.0); g = max(getattr(s, 'geoms', [s]), key=lambda p: p.area)
    xy = max((np.array(i.coords) for i in g.interiors), key=lambda c: Polygon(c).area)
    A_ = np.c_[2 * xy[:, 0], 2 * xy[:, 1], np.ones(len(xy))]; b = (xy ** 2).sum(1); cx, cy, c0 = np.linalg.lstsq(A_, b, rcond=None)[0]; r = math.sqrt(c0 + cx * cx + cy * cy)
    d, ang = math.hypot(cx, cy), math.degrees(math.atan2(cy, cx)); ok7 &= abs(d - R_ROD) < 0.05 and abs(ang - a) < 0.01 and abs(r - 40.4) < 0.02
    say(f'- {a:+.0f}°: 中心 ({cx:.3f}, {cy:.3f})、回る軸から {d:.3f} mm、角度 {ang:+.3f}°、内半径 {r:.3f} mm')

# ------------------------------------------------------------------ 8 土台とのすき間
say('\n## 8 土台とのすき間(z = 1 の切り口)')
cA, cD = A1.distance(base), D1.distance(base)
say(f'- A: {cA:.3f} mm、D: {cD:.3f} mm'); ok8 = abs(cA - 0.4) < 0.01 and abs(cD - 0.3) < 0.01

# ------------------------------------------------------------------ 9 輪の内側
say('\n## 9 輪の内側の段(C、0° の腕。中心 (280, 0))')
C0 = part['C+0']; n = C0.face_normals; c = C0.triangles_center; rr = np.hypot(c[:, 0] - R_ROD, c[:, 1])
flat = (n[:, 2] > 0.9) & (rr > 40.3) & (rr < 41.6) & (c[:, 2] > 0.05) & (c[:, 2] < T - 0.05)
say(f'- 内側(半径 40.3〜41.6、0.05 < z < {T - 0.05})の上向きの水平な面: {C0.area_faces[flat].sum():.4f} mm²')
prof = []
for z in np.r_[np.arange(0.5, 5.9, 1.0), np.arange(5.9, 7.0, 0.1), 6.98]:
    sc = C0.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1]); pts = np.vstack(sc.discrete)
    prof.append((z, np.hypot(pts[:, 0] - R_ROD, pts[:, 1]).min()))      # 輪の中心からいちばん近い縁 = 内半径
say('- 内半径と高さ: ' + '、'.join(f'z {z:.2f}: {r:.3f}' for z, r in prof))
dr = np.diff([r for _, r in prof]); dz = np.diff([z for z, _ in prof]); slope = dr / dz
ok9 = C0.area_faces[flat].sum() < 1e-3 and (dr >= -1e-3).all() and slope.max() < 1.05
say(f'- 隣どうしの傾き(半径の増え ÷ 高さの増え)の最大 {slope.max():.3f}(45° なら 1.0、段があれば大きくなる)')

# ------------------------------------------------------------------ 10 段の当たり
say('\n## 10 重ね継ぎの段の当たりのすき間(長さの向き)')
def xs_on(Pm, a, lat):
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    L = LineString([(-sa * lat, ca * lat), (400 * ca - sa * lat, 400 * sa + ca * lat)]).intersection(Pm)
    return sorted([sorted([g.coords[0][0] * ca + g.coords[0][1] * sa, g.coords[-1][0] * ca + g.coords[-1][1] * sa]) for g in getattr(L, 'geoms', [L]) if not g.is_empty and g.length > 0])
gaps = []
for a in ANGS:
    Bm, Cm = part[f'B{a:+.0f}'], part[f'C{a:+.0f}']
    zu, zl = T_LO + 1.6, T_LO - 0.6     # 上の層(突起・溝より上)、下の層
    for nm, lower, z, lat, r_lo_end, r_up_beg in (
            ('A 段 ↔ B 端', part['A'], zu, -10, None, None), ('A 端 ↔ B 段', part['A'], zl, -10, None, None),
            ('B 段 ↔ C 端', Cm, zl, -10, None, None), ('B 端 ↔ C 輪', Cm, zu, 0, None, None)):
        Li = xs_on(sec(lower, z), a, lat); Ui = xs_on(sec(Bm, z), a, lat)
        if nm.startswith('A'):
            ends = [iv[1] for iv in Li if iv[1] < 150]; starts = [iv[0] for iv in Ui]
            g = min(s - e for e in ends for s in starts if s - e > -1e-6)
        else:
            ends = [iv[1] for iv in Ui]; starts = [iv[0] for iv in Li]
            g = min(s - e for e in ends for s in starts if s - e > -1e-6)
        gaps.append(g); say(f'- {a:+.0f}° {nm}(z = {z:.1f}、横 {lat} mm): {g:.3f} mm')
ok10 = all(0.2 <= g <= 0.3 for g in gaps)

# ------------------------------------------------------------------ 11 高さ
say('\n## 11 高さ(組んだ形)')
zmax = max(t.bounds[1][2] for _, t in inst)
say(f'- 部品の上の面: {zmax:.2f} mm。ナット(M3、高さ {NUT_H})の上: {T + NUT_H:.1f} mm。M3×{BOLT_L:.0f} の先: 頭の座 z = {CB_H} から {CB_H + BOLT_L:.1f} mm(ナットにかかる長さ {CB_H + BOLT_L - T:.1f} mm)')
ok11 = zmax <= 9.4 and max(T + NUT_H, CB_H + BOLT_L) <= 12

# ------------------------------------------------------------------ 12 A_fit_test、13 ほぞ穴の壁
say('\n## 12 A_fit_test が直す前と同じか')
h_new = hashlib.md5(open(os.path.join(O, 'A_fit_test.stl'), 'rb').read()).hexdigest()
h_old = hashlib.md5(open(BAK_FIT, 'rb').read()).hexdigest() if os.path.exists(BAK_FIT) else '(写しがない)'
ok12 = h_new == h_old; say(f'- md5 今 {h_new}、直す前 {h_old}')
say('\n## 13 ほぞ穴のまわりの A の壁(z = 1)')
walls = []
for sgn in (1, -1):
    hole = box(-9.99, sgn * 59 - 5.5, -3.8, sgn * 59 + 5.5).difference(A1)        # A の中のほぞ穴
    head = hole.intersection(box(-7.2, -200, 200, 200))                           # その頭
    outer = LineString(A1.exterior.coords).difference(hole.buffer(0.05))           # A の外の線(ほぞ穴の縁を除く)
    walls.append(head.distance(outer))     # 壁の厚さ = ほぞ穴の頭から A の外の線までの最短
say(f'- ほぞ穴の頭から A の外の線まで: 左 {walls[0]:.2f} mm、右 {walls[1]:.2f} mm(A の後ろの端 x = -10 までの肩を含む)')
ok13 = min(walls) >= 1.2

# ------------------------------------------------------------------ 誤差の表
say('\n## 台座での誤差の見込み(片側、mm。部品は設計どおりの寸法とする)')
cx_play = dx_hit; ry_play = (yl + yr) / 2
say('| 原因 | 値 | -60° 接線 / 半径 | 0° 接線 / 半径 | +60° 接線 / 半径 |'); say('|---|---|---|---|---|')
rows = []
def proj(dx, dy, a):   # 平行移動 (dx, dy) を、角度 a の台座の接線・半径の向きへ
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a)); return abs(-sa * dx + ca * dy), abs(ca * dx + sa * dy)
rot_mm = R_ROD * math.radians(TH_A)
rows.append(('枠 A+D の回転', f'±{TH_A:.2f}°', [(rot_mm, 0.0)] * 3))
rows.append(('枠 A+D の前後(押し当てから前の止めまで、半分)', f'±{cx_play / 2:.2f} mm', [proj(cx_play / 2, 0, a) for a in ANGS]))
rows.append(('枠 A の左右', f'±{ry_play:.2f} mm', [proj(0, ry_play, a) for a in ANGS]))
jr = R_ROD - (R_LAP_A[0] + R_LAP_A[1]) / 2
rows.append(('つなぎ目 A–B の回転', f'±{jAB["回転"]:.3f}°', [(jr * math.radians(jAB['回転']), 0.0)] * 3))
rows.append(('つなぎ目 A–B のずれ', f'横 ±{(jAB["+横"] + jAB["-横"]) / 2:.2f}、長さ ±{(jAB["+長さ"] + jAB["-長さ"]) / 2:.2f} mm', [((jAB['+横'] + jAB['-横']) / 2, (jAB['+長さ'] + jAB['-長さ']) / 2)] * 3))
jr2 = R_ROD - (R_LAP_C[0] + R_LAP_C[1]) / 2
rows.append(('つなぎ目 B–C の回転', f'±{jBC["回転"]:.3f}°', [(jr2 * math.radians(jBC['回転']), 0.0)] * 3))
rows.append(('つなぎ目 B–C のずれ', f'横 ±{(jBC["+横"] + jBC["-横"]) / 2:.2f}、長さ ±{(jBC["+長さ"] + jBC["-長さ"]) / 2:.2f} mm', [((jBC['+横'] + jBC['-横']) / 2, (jBC['+長さ'] + jBC['-長さ']) / 2)] * 3))
rows.append(('輪と台座のすき間', '半径 0.4 mm', [(0.4, 0.4)] * 3))
for nm, v, ps in rows: say(f'| {nm} | {v} | ' + ' | '.join(f'{t:.2f} / {r:.2f}' for t, r in ps) + ' |')
tot = [(sum(r[2][i][0] for r in rows), sum(r[2][i][1] for r in rows)) for i in range(3)]
rss = [(math.sqrt(sum(r[2][i][0] ** 2 for r in rows)), math.sqrt(sum(r[2][i][1] ** 2 for r in rows))) for i in range(3)]
say('| **足し合わせ(最悪)** | | ' + ' | '.join(f'**{t:.2f} / {r:.2f}**' for t, r in tot) + ' |')
say('| 二乗和の平方根 | | ' + ' | '.join(f'{t:.2f} / {r:.2f}' for t, r in rss) + ' |')

# ------------------------------------------------------------------ まとめ
say('\n## まとめ(合格の線)')
for k, (nm, ok) in enumerate([('1 宙に浮く面 0(橋渡し ≤ 10 mm、45° より寝た斜面 0)', ok1), ('2 前へ 1 mm で土台に当たる', ok2), ('4 重なり 0', ok4), ('5 塊 1 つ・水密', ok5),
                              ('6 ねじ穴 12 か所', ok6), ('7 台座の中心 280 mm・3 つの角度、内半径 40.4', ok7), ('8 すき間 A 0.4・D 0.3', ok8), ('9 輪の内側に段なし', ok9),
                              ('10 段の当たり 0.2〜0.3', ok10), ('11 高さ', ok11), ('12 A_fit_test は同じ形', ok12), ('13 ほぞ穴の壁 ≥ 1.2 mm', ok13)]):
    say(f'- {"OK" if ok else "NG"}  {nm}')
open(os.path.join(H, 'check', 'check_all.txt'), 'w').write('\n'.join(lines) + '\n')
