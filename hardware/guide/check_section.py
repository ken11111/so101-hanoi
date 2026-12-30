# /// script
# dependencies = ["trimesh", "numpy", "matplotlib", "shapely", "networkx", "scipy", "manifold3d"]
# ///
"""確かめ用の断面の図 → check/section.png(T1b で、out/placement.json を使う形に直した)
  上 2 段: 組んだ形で 0° の腕を縦に切った断面(y = 0: 突起と溝、y = 10: ねじ)。左が A–B、右が B–C のつなぎ目。青 A、橙 B、緑 C
  下 1 段: 印刷する向き(ベッドの上)の B と C の断面。宙に浮く所がないことを見る
  使い方: uv run --script check_section.py
"""
import trimesh, numpy as np, os, json, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']
H = os.path.dirname(os.path.abspath(__file__)); O = os.path.join(H, 'out')
P = json.load(open(os.path.join(O, 'placement.json')))
def placed(k, i):
    t = trimesh.load(os.path.join(O, P[k]['file'])); t.apply_transform(np.array(P[k]['transforms'][i])); return t
A, B, C = placed('A', 0), placed('B', 1), placed('C', 1)      # 0° の腕(transforms の 2 番目)
fig, axs = plt.subplots(3, 2, figsize=(16, 8))
def draw(ax, m, y, c):
    s = m.section(plane_origin=[0, y, 0], plane_normal=[0, 1, 0])
    if s is None: return
    for e in s.discrete: ax.fill(e[:, 0], e[:, 2], color=c, alpha=.6)
for i, y in enumerate((0.0, 10.0)):
    for j, (x0, x1) in enumerate(((40, 100), (185, 250))):
        ax = axs[i, j]
        for m, c in ((A, 'tab:blue'), (B, 'tab:orange'), (C, 'tab:green')): draw(ax, m, y, c)
        ax.set_xlim(x0, x1); ax.set_ylim(-1, 10); ax.set_aspect('equal'); ax.grid(alpha=.3); ax.set_title(f'組んだ形 y = {y:.0f} mm, x {x0}〜{x1}(回る軸から)')
for j, (k, c, y) in enumerate((('B', 'tab:orange', 0.0), ('C', 'tab:green', 0.0))):
    ax = axs[2, j]; t = trimesh.load(os.path.join(O, P[k]['file'])); draw(ax, t, y, c)
    ax.axhline(0, color='k', lw=1); ax.set_ylim(-1, 10); ax.set_aspect('equal'); ax.grid(alpha=.3)
    ax.set_title(f'印刷する向きの {P[k]["file"]}(y = {y:.0f}、黒線 = ベッド)')
plt.tight_layout(); plt.savefig(os.path.join(H, 'check', 'section.png'), dpi=80)
for (n1, m1), (n2, m2) in ((('A', A), ('B', B)), (('B', B), ('C', C))):
    try: v = m1.intersection(m2).volume
    except Exception as e: v = f'(計算できない: {e})'
    print(f'{n1} と {n2} の重なりの体積: {v} mm³')
