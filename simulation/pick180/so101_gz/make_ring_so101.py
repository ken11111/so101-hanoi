#!/usr/bin/env python3
"""[so101_gz 用] 棒に刺すコマと棒の SDF を作る。作り方は hanoi_rod/make_ring.py と同じ(そのファイルは変えない):
  コマ: 外側 = 中のつまった円柱(collide_bitmask 1。ハンド、床、ほかのコマと当たる)。穴の内側 = 薄い箱 N 枚(bitmask 2。棒とだけ当たる。摩擦 0.05)
  棒  : bitmask 2(コマの外側とは当たらず、穴の内側と当たる。ロボットと床とは当たる)。static。先は半球
  違い: コマの壁が薄い(外径 30 mm、穴 22 mm で壁 4 mm)ので、穴の内側の箱を 2 mm 厚にし、外側とのすき間を 1 mm にした。外側の摩擦を 0.4 にした(段階 1 と同じ)
  使い方: python3 make_ring_so101.py groove (溝付きを sdf/<名前>_g.sdf に書く)
  使い方: python3 make_ring_so101.py groove2 (3個とも溝付きを sdf/<名前>_g2.sdf に書く。ring_s は壁が 4 mm なので深さ 1 mm、ほかは 2 mm。2026-11-23)
  使い方: python3 make_ring_so101.py groove3 (溝の幅 28 mm 版を sdf/<名前>_g3.sdf に書く。2026-11-28)
  使い方: python3 make_ring_so101.py      (sdf/ に ring_s.sdf、ring_m.sdf、ring_l.sdf、rod.sdf、rod_base.sdf(台座付き)を書く)
"""
import math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
N, T_WALL, MU_HOLE, MU_OUT = 12, 0.002, 0.05, 0.4
H, RH = 0.046, 0.011                       # コマの高さ、穴の半径
RINGS = {'ring_s': (0.015, 0.015, (0.95, 0.75, 0.1)), 'ring_m': (0.0185, 0.032, (0.2, 0.6, 0.95)), 'ring_l': (0.0225, 0.055, (0.9, 0.3, 0.3))}   # 外の半径、質量(PLA で中まで詰めた量の約 8割)、色
ROD_R, ROD_L = 0.004, 0.125
def surf(mask, mu):
    return (f'<surface><contact><collide_bitmask>{mask}</collide_bitmask></contact>'
            f'<friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>')
GW, GD = 0.022, 0.002                 # 溝の幅・深さ(ハンドの爪の上下の厚み: 固定の指 18〜20 mm、動く指 12〜14 mm。2026-11-22)
def ring(name, r, mass, rgb, groove=False, gd=None):
    GD_ = GD if gd is None else gd
    ixx = mass * (3 * (r * r + RH * RH) + H * H) / 12; izz = mass * (r * r + RH * RH) / 2
    col = ' '.join(map(str, rgb)); dark = ' '.join(str(round(v * 0.25, 3)) for v in rgb)
    mat = lambda c: f'<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material>'
    if groove:      # 外側に、ぐるりと 1周の溝(幅 GW、深さ GD、中心はコマの高さの中央 = つかむ高さ)。下・溝・上の 3つの円柱で作る
        z1, z2 = H / 2 - GW / 2, H / 2 + GW / 2
        outer = ''.join(f'<collision name="outer{k}"><pose>0 0 {(a + b) / 2} 0 0 0</pose><geometry><cylinder><radius>{rr}</radius><length>{b - a}</length></cylinder></geometry>{surf(1, MU_OUT)}</collision>'
                        f'<visual name="outer{k}"><pose>0 0 {(a + b) / 2} 0 0 0</pose><geometry><cylinder><radius>{rr}</radius><length>{b - a}</length></cylinder></geometry>{mat(col)}</visual>'
                        for k, (a, b, rr) in enumerate([(0, z1, r), (z1, z2, r - GD_), (z2, H, r)]))
    else:
        outer = (f'<collision name="outer"><pose>0 0 {H / 2} 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>{H}</length></cylinder></geometry>{surf(1, MU_OUT)}</collision>'
                 f'<visual name="outer"><pose>0 0 {H / 2} 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>{H}</length></cylinder></geometry>{mat(col)}</visual>')
    geo = (outer +
           f'<visual name="hole"><pose>0 0 {H - 0.0004} 0 0 0</pose><geometry><cylinder><radius>{RH}</radius><length>0.001</length></cylinder></geometry>{mat(dark)}</visual>')
    w = 2 * (RH + T_WALL) * math.tan(math.pi / N)
    assert math.hypot(RH + T_WALL, w / 2) < r - (GD_ if groove else 0) - (0.0005 if gd is not None else 0.001), '穴が大きすぎる'   # ring_s の溝 1 mm では余裕 0.54 mm(棒は穴の内側の箱とだけ当たるので足りる)
    for i in range(N):
        a = 2 * math.pi * i / N; d = RH + T_WALL / 2
        geo += (f'<collision name="hole{i}"><pose>{d * math.cos(a):.6f} {d * math.sin(a):.6f} {H / 2} 0 0 {a:.6f}</pose>'
                f'<geometry><box><size>{T_WALL} {w:.6f} {H - 0.004}</size></box></geometry>{surf(2, MU_HOLE)}</collision>')
    return (f'<?xml version="1.0" ?><sdf version="1.8"><model name="{name}"><link name="link"><inertial><pose>0 0 {H / 2} 0 0 0</pose><mass>{mass}</mass>'
            f'<inertia><ixx>{ixx:.4e}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{ixx:.4e}</iyy><iyz>0</iyz><izz>{izz:.4e}</izz></inertia></inertial>{geo}</link></model></sdf>')
def rod(name='rod'):
    mat = '<material><ambient>0.75 0.75 0.78 1</ambient><diffuse>0.75 0.75 0.78 1</diffuse></material>'
    cyl = f'<geometry><cylinder><radius>{ROD_R}</radius><length>{ROD_L - ROD_R}</length></cylinder></geometry>'
    sph = f'<geometry><sphere><radius>{ROD_R}</radius></sphere></geometry>'
    return (f'<?xml version="1.0" ?><sdf version="1.8"><model name="{name}"><static>true</static><link name="link">'
            f'<collision name="body"><pose>0 0 {(ROD_L - ROD_R) / 2} 0 0 0</pose>{cyl}{surf(2, MU_HOLE)}</collision><visual name="body"><pose>0 0 {(ROD_L - ROD_R) / 2} 0 0 0</pose>{cyl}{mat}</visual>'
            f'<collision name="tip"><pose>0 0 {ROD_L - ROD_R} 0 0 0</pose>{sph}{surf(2, MU_HOLE)}</collision><visual name="tip"><pose>0 0 {ROD_L - ROD_R} 0 0 0</pose>{sph}{mat}</visual>'
            f'</link></model></sdf>')
BASE_R, BASE_T = 0.040, 0.015          # 台座(hanoi_rod/print3d/rod_base_flat.scad と同じ)
def rod_base(name='rod_base'):
    """台座付きの棒。台座は円板(コマの外側、ロボット、床と当たる。bitmask は指定しない)。棒は台座の上に ROD_L 出る"""
    mat = '<material><ambient>0.75 0.75 0.78 1</ambient><diffuse>0.75 0.75 0.78 1</diffuse></material>'
    matb = '<material><ambient>0.35 0.35 0.38 1</ambient><diffuse>0.35 0.35 0.38 1</diffuse></material>'
    cyl = f'<geometry><cylinder><radius>{ROD_R}</radius><length>{ROD_L - ROD_R}</length></cylinder></geometry>'
    sph = f'<geometry><sphere><radius>{ROD_R}</radius></sphere></geometry>'
    base = f'<geometry><cylinder><radius>{BASE_R}</radius><length>{BASE_T}</length></cylinder></geometry>'
    z0 = BASE_T
    return (f'<?xml version="1.0" ?><sdf version="1.8"><model name="{name}"><static>true</static><link name="link">'
            f'<collision name="base"><pose>0 0 {BASE_T / 2} 0 0 0</pose>{base}<surface><friction><ode><mu>{MU_OUT}</mu><mu2>{MU_OUT}</mu2></ode></friction></surface></collision>'
            f'<visual name="base"><pose>0 0 {BASE_T / 2} 0 0 0</pose>{base}{matb}</visual>'
            f'<collision name="body"><pose>0 0 {z0 + (ROD_L - ROD_R) / 2} 0 0 0</pose>{cyl}{surf(2, MU_HOLE)}</collision><visual name="body"><pose>0 0 {z0 + (ROD_L - ROD_R) / 2} 0 0 0</pose>{cyl}{mat}</visual>'
            f'<collision name="tip"><pose>0 0 {z0 + ROD_L - ROD_R} 0 0 0</pose>{sph}{surf(2, MU_HOLE)}</collision><visual name="tip"><pose>0 0 {z0 + ROD_L - ROD_R} 0 0 0</pose>{sph}{mat}</visual>'
            f'</link></model></sdf>')

if __name__ == '__main__' and sys.argv[1:] == ['groove']:   # 溝付き(ring_m、ring_l だけ。ring_s は壁が 4 mm と薄いので溝なし)を sdf/<名前>_g.sdf に書く。今までの sdf は変えない
    for n, (r, m, c) in RINGS.items(): open(f'{HERE}/sdf/{n}_g.sdf', 'w').write(ring(n, r, m, c, groove=(n != 'ring_s')))
    print('書いた:', sorted(f for f in os.listdir(f'{HERE}/sdf') if f.endswith('_g.sdf')))
elif __name__ == '__main__' and sys.argv[1:] == ['groove2']:
    for n, (r, m, c) in RINGS.items(): open(f'{HERE}/sdf/{n}_g2.sdf', 'w').write(ring(n, r, m, c, groove=True, gd=0.001 if n == 'ring_s' else None))
    print('書いた:', sorted(f for f in os.listdir(f'{HERE}/sdf') if f.endswith('_g2.sdf')))
elif __name__ == '__main__' and sys.argv[1:] == ['groove3']:   # 2026-11-28: 溝の幅を 22 → 28 mm(固定の指 18〜20 mm が上下の縁にはさまったので。上の縁は残す。ずり落ちを止めるため)。深さは _g2 と同じ
    GW = 0.028
    for n, (r, m, c) in RINGS.items(): open(f'{HERE}/sdf/{n}_g3.sdf', 'w').write(ring(n, r, m, c, groove=True, gd=0.001 if n == 'ring_s' else None))
    print('書いた:', sorted(f for f in os.listdir(f'{HERE}/sdf') if f.endswith('_g3.sdf')))
elif __name__ == '__main__':
    for n, (r, m, c) in RINGS.items(): open(f'{HERE}/sdf/{n}.sdf', 'w').write(ring(n, r, m, c))
    open(f'{HERE}/sdf/rod.sdf', 'w').write(rod())
    open(f'{HERE}/sdf/rod_base.sdf', 'w').write(rod_base())
    print('書いた:', sorted(os.listdir(f'{HERE}/sdf')))
