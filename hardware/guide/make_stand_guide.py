# /// script
# requires-python = ">=3.10"
# dependencies = ["manifold3d>=3", "numpy", "trimesh", "shapely", "matplotlib", "networkx", "scipy"]
# ///
"""[SO-ARM101] 棒の台座(3 つ)を、腕の土台から決まった向きと距離に置くための当て板。2026-12-13(T1b で直した版)
  使い方: uv run --script make_stand_guide.py   (確かめは uv run --script check_all.py)
  出力(どれも「印刷する向き」。下の面をベッドに置く。サポートは要らない):
          out/A_collar.stl     … 土台の前半分にはめる枠 + 3 本の付け根。重ねる所は下半分。そのまま印刷。1 個
          out/B_bar.stl        … A と C をつなぐ棒。両端は上半分。裏返した向きで出している。3 個(同じ形)
          out/C_ring.stl       … 台座(半径 40 mm)を入れる輪 + 舌。舌は下半分。そのまま印刷。3 個(同じ形)
          out/D_hook_L.stl / D_hook_R.stl … 前へ抜けない止め(左・右)。A に上から差し込む。そのまま印刷。各 1 個
          out/A_fit_test.stl   … A の枠だけ、2 mm(直す前と同じ形。印刷して、はまるのを確かめ済み)
          out/A_fit_test2.stl  … A_fit_test に D を差す穴を足した 2 mm の版
          out/D_fit_test_L.stl / D_fit_test_R.stl … D の 2 mm の版(A_fit_test2 と組んで、止めの当たりを見る)
          out/C_fit_test.stl   … 輪の下 2 mm だけ。台座が入るかを先に確かめる
          out/assembly.stl     … 組み上がり(回る軸の座標。印刷しない)
          out/placement.json   … 印刷の向きの STL から、組んだ位置への変換(check_all.py が使う)
          check/top.png        … 上から見た図
  座標(mm): 原点 = 土台が回る軸(URDF の shoulder_pan、base_link の x 38.8 mm)、+X = 腕の正面、+Y = 腕から見て左、Z = 机から上。
  台座の中心は、回る軸から R_ROD = 280 mm、角度 -60°(右)・0°・60°(左)。シミュレーション(g3g、R_ROD=0.28)と同じ。
  つなぎ目は「重ね継ぎ」: 下の部品(A・C)は下半分、上の部品(B)は上半分。下の部品の上に向きを決める突起、上の部品の下に溝。
    M3 ねじは下から差す(頭は下の部品の机側のくぼみ)。ナットは B の上。
"""
import math, os, json
import numpy as np, trimesh
from shapely.geometry import Polygon, box as sbox, Point
from shapely.ops import unary_union
from shapely import affinity
from manifold3d import Manifold, CrossSection, OpType

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(HERE, 'out'); CHK = os.path.join(HERE, 'check')
BASE_STL = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../simulation/pick180/so101_gz/assets/base_so101_v2.stl')

# ------------------------------------------------------------------ 変数(mm、度)
PAN_X = 38.8353      # base_link での回る軸の x
R_ROD = 280.0        # 回る軸から台座の中心まで(変えない)
ANGS = (-60.0, 0.0, 60.0)
DISC_R = 40.0        # 台座の半径(rod_base_flat.scad の R)
CLR_BASE = 0.4       # 枠 A と土台のすき間(A_fit_test で実物に合うと確かめた。変えない)
CLR_DISC = 0.4       # 台座とのすき間(半径で。輪の内半径 40.4、変えない)
T = 7.0              # 板の厚さ(T1b: 5 → 7。キャップねじの頭が下のくぼみに入るように。土台の板は約 9.4 mm)
T_LO = 4.3           # 重ねる所の下の部品(A・C)の厚さ。くぼみ 3.3 + 天井 1.0
T_UP = T - T_LO      # 重ねる所の上の部品(B)の厚さ 2.7
W_COLLAR = 14.0      # 枠の幅
X_CUT = -10.0        # 枠 A は、回る軸から x がこれより前だけ(土台の後ろは机の端に近いことがあるので開ける)
W_BAR = 30.0         # 棒の幅
LAP = 40.0           # 重ねる長さ
G_STEP = 0.25        # 重ねる所の段の当たりのすき間(T1b で追加。長さの向きの位置は突起の両端で決める)
R_LAP_A = (50.0, 90.0)                       # A と B を重ねる範囲(回る軸からの距離)
W_RING = 4.0         # 輪の壁の厚さ
R_RING_OUT = R_ROD - DISC_R - CLR_DISC - W_RING                      # 輪の外側(中心線の上) 235.6
R_LAP_C = (R_RING_OUT - LAP, R_RING_OUT)                             # B と C を重ねる範囲
H_RING = T           # 輪の高さ(T1b: 5 → 7)
NOTCH_Z = 2.0        # 指の切り欠きの底の高さ(この下は輪がつながっている)
CHAM = 1.0           # 輪の内側の上の面取り(45°、内半径 40.4 から 41.4 へ。T1b: 段のない斜面に)
KEY_W, KEY_H, KEY_CLR = 6.0, 1.0, 0.1         # 向きを決める突起(幅・高さ)と、溝とのすき間(横も長さの向きも片側)
KEY_INSET = 3.0      # 突起の端を、重ねる範囲の端から内へ
GROOVE_H = KEY_H + 0.2
BOLT_D, CB_D, CB_H = 3.3, 6.5, 3.3            # M3 の穴、下の頭のくぼみ(径・深さ。T1b: 深さ 2 → 3.3)
# 前へ抜けない止め D(T1b で追加)
CLR_HOOK = 0.3       # D と土台の後ろの斜めの辺とのすき間
W_HOOK = 14.1        # D の帯の幅(外側の線が A と同じになる 0.3 + 14.1 = 0.4 + 14.0)
X_HOOK_BACK = -38.0  # D のいちばん後ろ(土台の後ろの端 -61.2 より 23 mm 前。クランプを付ける後ろの耳 x<-45 にもかからない)
G_SEAM = 0.2         # A の端(x = X_CUT)と D の間
TAB_Y = 59.0         # T 字のほぞの中心の |y|
TAB_STEM = (X_CUT - G_SEAM, -7.0, 5.0)        # 首: x の範囲と幅
TAB_HEAD = (-7.0, -4.0, 9.0)                  # 頭: x の範囲と幅(10 だと A の外の壁が 1.4 mm と薄いので 9)
DT_CLR = 0.15        # ほぞとほぞ穴のすき間(片側)
FIT_H = 2.0          # 確かめ用の薄い部品の厚さ
SEG = 128

def cs(poly):        # shapely → CrossSection
    if poly.geom_type == 'MultiPolygon': return CrossSection.batch_boolean([cs(p) for p in poly.geoms], OpType.Add)
    from shapely.geometry.polygon import orient
    poly = orient(poly, 1.0)      # 外は左回り、穴は右回り(manifold は Positive の塗り方)
    loops = [np.array(poly.exterior.coords)[:-1]] + [np.array(i.coords)[:-1] for i in poly.interiors]
    return CrossSection(loops)
def ext(poly, z0, z1): return Manifold.extrude(cs(poly), z1 - z0).translate([0, 0, z0])
def to_tm(m): g = m.to_mesh(); return trimesh.Trimesh(vertices=np.asarray(g.vert_properties)[:, :3], faces=np.asarray(g.tri_verts))
def rot(p, a): return affinity.rotate(p, a, origin=(0, 0))
def strip(r0, r1, w, a=0.0): return rot(sbox(r0, -w / 2, r1, w / 2), a)      # 角度 a の向きの、r0〜r1 の帯
def mirror_y(p): return affinity.scale(p, 1, -1, origin=(0, 0))

# ------------------------------------------------------------------ 土台の外形(机に近い高さ 2 mm での切り口。リブを含むどの高さでも、この外へは出ない)
Tb = trimesh.transformations.euler_matrix(1.5708, 0, 1.5708, 'sxyz'); Tb[:3, 3] = [-0.00636471, 0, -0.0024]
bm = trimesh.load(BASE_STL); bm.apply_transform(Tb); bm.apply_scale(1000); bm.apply_translation([-PAN_X, 0, 0])
sec = bm.section(plane_origin=[0, 0, 2.0], plane_normal=[0, 0, 1])
outline = max((Polygon(np.c_[e[:, 0], e[:, 1]]) for e in sec.discrete), key=lambda p: p.area).buffer(0)   # いちばん外の輪
outline = Polygon(outline.exterior)   # 穴は埋める
print(f'土台の外形: x {outline.bounds[0]:.1f}〜{outline.bounds[2]:.1f}、y {outline.bounds[1]:.1f}〜{outline.bounds[3]:.1f}(回る軸から)')
base_keep_out = outline.buffer(CLR_BASE, join_style=2)

# ------------------------------------------------------------------ 重ね継ぎの部品(0° の向きで作る)
def key_poly(r_lap): return strip(r_lap[0] + KEY_INSET, r_lap[1] - KEY_INSET, KEY_W)
def groove_poly(r_lap): return strip(r_lap[0] + KEY_INSET - KEY_CLR, r_lap[1] - KEY_INSET + KEY_CLR, KEY_W + 2 * KEY_CLR)   # 両端も閉じている
def bolts(r_lap, a=0.0):  # 重ねる所の 2 本の位置(突起を避けて、幅の中心から 10 mm 横)
    rs = (r_lap[0] + LAP * 0.25, r_lap[0] + LAP * 0.75); ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    return [(r * ca + 10 * -sa, r * sa + 10 * ca) for r in rs]
def holes(m, pts, counterbore):
    for x, y in pts:
        m = m - Manifold.cylinder(40, BOLT_D / 2, quality=48).translate([x, y, -10])
        if counterbore: m = m - Manifold.cylinder(CB_H + 0.01, CB_D / 2, quality=48).translate([x, y, -0.01])
    return m
def lower_lap(m, r_lap, step_side):
    """下の部品: 重ねる範囲を下半分 T_LO にし、上に突起。step_side は段(全厚の所)の側: 'in' か 'out'"""
    r0, r1 = r_lap
    cut = strip(r0, r1 + 50, W_BAR + 1) if step_side == 'in' else strip(r0 - 50, r1, W_BAR + 1)
    m = m - ext(cut, T_LO, T + 1)
    return m + ext(key_poly(r_lap), T_LO - 0.01, T_LO + KEY_H)

# ------------------------------------------------------------------ D: 前へ抜けない止め(左 = +y、右は鏡)
hook_L = (outline.buffer(CLR_HOOK + W_HOOK, join_style=2).difference(outline.buffer(CLR_HOOK, join_style=2))
          .intersection(sbox(X_HOOK_BACK, 30, X_CUT - G_SEAM, 200)))
tab_L = unary_union([sbox(TAB_STEM[0] - 0.01, TAB_Y - TAB_STEM[2] / 2, TAB_STEM[1] + 0.01, TAB_Y + TAB_STEM[2] / 2),
                     sbox(TAB_HEAD[0], TAB_Y - TAB_HEAD[2] / 2, TAB_HEAD[1], TAB_Y + TAB_HEAD[2] / 2)])
D2_L = unary_union([hook_L, tab_L]); D2_R = mirror_y(D2_L)
socket_L = unary_union([sbox(X_CUT - 1, TAB_Y - TAB_STEM[2] / 2, TAB_STEM[1], TAB_Y + TAB_STEM[2] / 2),
                        sbox(TAB_HEAD[0], TAB_Y - TAB_HEAD[2] / 2, TAB_HEAD[1], TAB_Y + TAB_HEAD[2] / 2)]).buffer(DT_CLR, join_style=2)
sockets = unary_union([socket_L, mirror_y(socket_L)])

# ------------------------------------------------------------------ A: 枠 + 3 本の付け根(そのまま印刷)
collar = outline.buffer(CLR_BASE + W_COLLAR, join_style=2).difference(base_keep_out).intersection(sbox(X_CUT, -500, 500, 500))
stubs = unary_union([strip(0, R_LAP_A[1] - G_STEP, W_BAR, a) for a in ANGS]).difference(base_keep_out)
A2 = unary_union([collar, stubs]).difference(base_keep_out).difference(sockets)
A = ext(A2, 0, T)
for a in ANGS:
    lapA = Manifold.extrude(cs(strip(R_LAP_A[0], R_LAP_A[1] + 50, W_BAR + 1)), T + 1 - T_LO).translate([0, 0, T_LO])
    A = A - lapA.rotate([0, 0, a])
    A = A + ext(key_poly(R_LAP_A), T_LO - 0.01, T_LO + KEY_H).rotate([0, 0, a])
    A = holes(A, bolts(R_LAP_A, a), True)

# ------------------------------------------------------------------ B: 棒(0° の向きで作る。両端は上半分)
B2 = strip(R_LAP_A[0] + G_STEP, R_LAP_C[1] - G_STEP, W_BAR)
B = ext(B2, 0, T)
for r_lap in (R_LAP_A, R_LAP_C):
    B = B - ext(strip(r_lap[0] - (1 if r_lap is R_LAP_A else 0), r_lap[1] + (1 if r_lap is R_LAP_C else 0), W_BAR + 1), -1, T_LO)
    B = B - ext(groove_poly(r_lap), T_LO - 0.01, T_LO + GROOVE_H)
    B = holes(B, bolts(r_lap), False)

# ------------------------------------------------------------------ C: 輪 + 舌(0° の向き、中心は R_ROD。舌は下半分)
inner = Point(R_ROD, 0).buffer(DISC_R + CLR_DISC, 256)
ring_full = Point(R_ROD, 0).buffer(DISC_R + CLR_DISC + W_RING, 256).difference(inner)
notch = unary_union([sbox(R_ROD - 10, -60, R_ROD + 10, -DISC_R + 2), sbox(R_ROD - 10, DISC_R - 2, R_ROD + 10, 60)])   # 台座を指でつまむ切り欠き(左右)
ring = ring_full.difference(notch)      # 切り欠きは NOTCH_Z から上だけ(下まで切ると、輪の奥の弧が離れた別の部品になる)
tongue = strip(R_LAP_C[0] + G_STEP, R_LAP_C[1] + W_RING, W_BAR).difference(inner)
C = ext(ring_full, 0, NOTCH_Z) + ext(ring, NOTCH_Z, H_RING) + ext(tongue, 0, T_LO)
C = C + ext(key_poly(R_LAP_C), T_LO - 0.01, T_LO + KEY_H)
C = holes(C, bolts(R_LAP_C), True)
# 面取り: 内半径 40.4 から 45° で広げる円すい。下へ 0.5 mm 延ばして(穴の中なので削るものはない)、壁との境に段が出ないようにする
NQ = 1024
cone = Manifold.cylinder(CHAM + 1.0, DISC_R + CLR_DISC - 0.5, DISC_R + CLR_DISC + CHAM + 0.5, quality=NQ).translate([R_ROD, 0, H_RING - CHAM - 0.5])
C = C - cone
C2 = unary_union([ring_full, tongue])      # 上から見た形(図用)

# ------------------------------------------------------------------ D(そのまま印刷)
D_L = ext(D2_L, 0, T); D_R = ext(D2_R, 0, T)

# ------------------------------------------------------------------ 書き出し
os.makedirs(OUT, exist_ok=True); os.makedirs(CHK, exist_ok=True)
FLIP = trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0])      # x 軸まわりに 180°(裏返し)
def Tr(x, y, z): M = np.eye(4); M[:3, 3] = [x, y, z]; return M
def save(m, fn, M_print):
    """M_print: 組んだ形 → 印刷の向き。STL は印刷の向き。組むときは逆変換"""
    t = to_tm(m); t.apply_transform(M_print); assert abs(t.bounds[0][2]) < 1e-6, fn
    t.export(os.path.join(OUT, fn)); return t, np.linalg.inv(M_print)
place = {}; asm = []
M_A = np.eye(4); tA, _ = save(A, 'A_collar.stl', M_A); place['A'] = [np.eye(4)]
M_B = Tr(-R_LAP_A[0], 0, T) @ FLIP        # 裏返して(z → T - z)、原点の近くへ
tB, invB = save(B, 'B_bar.stl', M_B)
M_C = Tr(-R_LAP_C[0], 0, 0); tC, invC = save(C, 'C_ring.stl', M_C)
tDL, _ = save(D_L, 'D_hook_L.stl', np.eye(4)); tDR, _ = save(D_R, 'D_hook_R.stl', np.eye(4))
place['B'] = [trimesh.transformations.rotation_matrix(math.radians(a), [0, 0, 1]) @ invB for a in ANGS]
place['C'] = [trimesh.transformations.rotation_matrix(math.radians(a), [0, 0, 1]) @ invC for a in ANGS]
place['D_L'] = [np.eye(4)]; place['D_R'] = [np.eye(4)]
files = {'A': 'A_collar.stl', 'B': 'B_bar.stl', 'C': 'C_ring.stl', 'D_L': 'D_hook_L.stl', 'D_R': 'D_hook_R.stl'}
json.dump({k: {'file': files[k], 'transforms': [np.asarray(M).tolist() for M in v]} for k, v in place.items()}, open(os.path.join(OUT, 'placement.json'), 'w'), indent=1)
printed = {'A': tA, 'B': tB, 'C': tC, 'D_L': tDL, 'D_R': tDR}
for k, Ms in place.items():
    for M in Ms: t = printed[k].copy(); t.apply_transform(M); asm.append(t)
trimesh.util.concatenate(asm).export(os.path.join(OUT, 'assembly.stl'))
# 確かめ用の薄い部品
save(ext(collar, 0, FIT_H), 'A_fit_test.stl', np.eye(4))                       # 直す前と同じ形
save(ext(collar.difference(sockets), 0, FIT_H), 'A_fit_test2.stl', np.eye(4))  # D を差す穴つき
save(ext(D2_L, 0, FIT_H), 'D_fit_test_L.stl', np.eye(4)); save(ext(D2_R, 0, FIT_H), 'D_fit_test_R.stl', np.eye(4))
save(ext(ring_full, 0, FIT_H), 'C_fit_test.stl', M_C)                          # 輪の下 2 mm
for n, t in printed.items(): b = t.bounds; print(f'{n}: 印刷の向きの大きさ {b[1][0]-b[0][0]:.1f} × {b[1][1]-b[0][1]:.1f} × {b[1][2]-b[0][2]:.1f} mm')
print('土台との最小のすき間 [mm]: A', round(A2.distance(outline), 3), '(目標', CLR_BASE, ')、D', round(min(D2_L.distance(outline), D2_R.distance(outline)), 3), '(目標', CLR_HOOK, ')')

# ------------------------------------------------------------------ 上から見た図
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt; plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'IPAexGothic', 'DejaVu Sans']
fig, axs = plt.subplots(1, 2, figsize=(16, 9), gridspec_kw={'width_ratios': [1.1, 1]})
for k, ax in enumerate(axs):
    def draw(p, **kw):
        for g in (p.geoms if hasattr(p, 'geoms') else [p]):
            ax.fill(*g.exterior.xy, **kw)
            for i in g.interiors: ax.fill(*i.xy, color='w')
    draw(outline, color='0.6')
    draw(A2, color='tab:blue', alpha=.6); draw(D2_L, color='tab:red', alpha=.7); draw(D2_R, color='tab:red', alpha=.7)
    for a in ANGS:
        draw(rot(B2, a), color='tab:orange', alpha=.6); draw(rot(C2, a), color='tab:green', alpha=.6)
        c = Point(R_ROD * math.cos(math.radians(a)), R_ROD * math.sin(math.radians(a))); ax.plot(*c.buffer(DISC_R).exterior.xy, 'k--', lw=.8); ax.plot(c.x, c.y, 'k+')
        if k == 0: ax.annotate(f'{a:+.0f}°  280 mm', (c.x, c.y + 50), ha='center')
    ax.plot(0, 0, 'r+', ms=15); ax.set_aspect('equal'); ax.grid(alpha=.3); ax.set_xlabel('前へ [mm](回る軸から)'); ax.set_ylabel('左へ [mm]')
    if k == 1:
        ax.set_xlim(-70, 40); ax.set_ylim(-75, 75)
        ax.axvline(X_CUT, color='k', lw=.6, ls=':'); ax.annotate(f'x = {X_CUT:.0f}(A の後ろの端)', (X_CUT + 1, -72), fontsize=8)
        ax.annotate('D(止め)\n斜めの辺の後ろに当てる', (-34, 62), fontsize=9, color='tab:red')
        ax.set_title('土台のまわりの拡大(赤: D、T 字のほぞで A に上から差す)')
axs[0].set_title('上から見た当て板(灰: 土台、青: A 枠、橙: B 棒、緑: C 輪、赤: D 止め、点線: 台座)', fontsize=10)
plt.savefig(os.path.join(CHK, 'top.png'), dpi=100, bbox_inches='tight')
