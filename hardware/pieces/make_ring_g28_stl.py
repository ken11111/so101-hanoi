#!/usr/bin/env python3
"""[SO-ARM101 用] 溝 28 mm のコマ(シミュレーションの sdf/ring_*_g3.sdf、モデル so101_g3a と同じ形)の STL を書き出す。python3 だけで動く。
  hanoi_rod/print3d/make_ring_stl.py(溝なし。そのファイルと STL は変えていない)の写しに、溝を足したもの。2026-11-30
  使い方: python3 make_ring_g28_stl.py        → ring_so101_g28_od30.stl、_od37.stl、_od45.stl。面のつながりと体積を確かめて表示する
  形: 外径 30 / 37 / 45、高さ 46、穴 22。外側に 1周の溝(幅 28 = コマの底から 9〜37 mm、深さ 外径 30 は 1 mm・37 と 45 は 2 mm)。
      上下の角は 0.8 mm 面取り。溝の角は面取りなし(シミュレーションと同じ)
"""
import math, struct, sys
from collections import Counter
ID, HT, C, N = 22.0, 46.0, 0.8, 160
GW = 28.0                                  # 溝の幅(make_ring_so101.py groove3 の GW = 0.028)
GD = {30: 1.0, 37: 2.0, 45: 2.0}           # 溝の深さ(外径 30 は壁が 4 mm なので 1 mm)
def ring(od):
    r, gd = od / 2, GD[od]; z1, z2 = HT / 2 - GW / 2, HT / 2 + GW / 2
    prof = [(ID / 2 + C, 0), (r - C, 0), (r, C), (r, z1), (r - gd, z1), (r - gd, z2), (r, z2), (r, HT - C), (r - C, HT),
            (ID / 2 + C, HT), (ID / 2, HT - C), (ID / 2, C)]
    V = []; T = []
    for k, (rr, z) in enumerate(prof):
        for i in range(N):
            a = 2 * math.pi * i / N; V.append((rr * math.cos(a), rr * math.sin(a), z))
    idx = lambda k, i: (k % len(prof)) * N + i % N
    for k in range(len(prof)):
        for i in range(N):
            a, b, c, d = idx(k, i), idx(k + 1, i), idx(k + 1, i + 1), idx(k, i + 1)
            T += [(a, b, c), (a, c, d)]
    cross = lambda p, q: (p[1] * q[2] - p[2] * q[1], p[2] * q[0] - p[0] * q[2], p[0] * q[1] - p[1] * q[0])
    vol = sum(sum(V[t[0]][j] * cross(V[t[1]], V[t[2]])[j] for j in range(3)) for t in T) / 6
    if vol < 0: T = [(a, c, b) for a, b, c in T]; vol = -vol
    e = Counter((t[j], t[(j + 1) % 3]) for t in T for j in range(3)); bad = sum(1 for (a, b), n in e.items() if n != 1 or e.get((b, a)) != 1)
    out = f'ring_so101_g28_od{od:g}.stl'
    with open(out, 'wb') as f:
        f.write(b'ring_so101_g28'.ljust(80, b' ')); f.write(struct.pack('<I', len(T)))
        for t in T:
            p = [V[j] for j in t]; u = [p[1][j] - p[0][j] for j in range(3)]; w = [p[2][j] - p[0][j] for j in range(3)]
            n = cross(u, w); l = math.sqrt(sum(x * x for x in n)) or 1
            f.write(struct.pack('<12fH', *(x / l for x in n), *p[0], *p[1], *p[2], 0))
    print(f'{out}: 三角形 {len(T)}、体積 {vol / 1000:.1f} cm³(PLA で中まで詰めると {vol / 1000 * 1.24:.0f} g)、溝 {z1:.0f}〜{z2:.0f} mm・深さ {gd:g} mm、つながりの不良 {bad}')
for od in [int(v) for v in sys.argv[1:]] or [30, 37, 45]:
    ring(od)
