#!/usr/bin/env python3
"""[so101_gz 用] 確認: 床に立てた円柱(コマの代わり。穴なし)を、上から標準のハンドでつかんで持ち上げられるか。シミュレーションの時刻で数える。
  使い方(コンテナの中。so101_gz.launch.py の起動中): python3 grasp_check.py [外径 mm …=30 35 40 45 50 58]
  手順: 円柱を土台から 0.20 m の所に出す → ハンドを 100度に開き、上 60 mm へ → 下ろす(円柱の上の面が手のひらから TOP の深さ、
        円柱が固定の指から 2 mm 離れた所) → 閉じる → 60 mm 持ち上げて 2秒 → 円柱の高さと傾きを見る → 放して円柱を消す
  円柱: 高さ 46 mm、40 g、摩擦 MU。ハンドの当たりは箱(gen_urdf.py)、摩擦 1.0
"""
import math, re, subprocess, sys, time, rclpy, numpy as np
sys.path.insert(0, '/workspace/pick180/so101_gz')
import so101_kin as K
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
H, MASS, MU, R0, TOP, GAP = 0.046, 0.040, 0.4, 0.20, 0.058, 0.005   # GAP: 下ろすときの、固定の指と円柱のすき間

def sh(c): return subprocess.run(c, shell=True, capture_output=True, text=True, timeout=30).stdout
def ring_sdf(d):
    r = d / 2; ixx = MASS * (3 * r * r + H * H) / 12; izz = MASS * r * r / 2
    return (f'<sdf version="1.8"><model name="ring"><link name="link"><inertial><mass>{MASS}</mass><inertia><ixx>{ixx}</ixx><iyy>{ixx}</iyy><izz>{izz}</izz>'
            f'<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial><collision name="c"><geometry><cylinder><radius>{r}</radius><length>{H}</length></cylinder></geometry>'
            f'<surface><friction><ode><mu>{MU}</mu><mu2>{MU}</mu2></ode></friction></surface></collision><visual name="v"><geometry><cylinder><radius>{r}</radius><length>{H}</length></cylinder></geometry>'
            f'<material><ambient>0.2 0.5 0.9 1</ambient><diffuse>0.2 0.5 0.9 1</diffuse></material></visual></link></model></sdf>')
def pose(name='ring'):
    out = sh('timeout 5 ign topic -e -n 1 -t /world/default/pose/info')
    for blk in out.split('pose {')[1:]:
        m = re.search(r'name: "([^"]+)"', blk)
        if m and m.group(1) == name:
            g = lambda k: {a: float(b) for a, b in re.findall(r'([xyzw]): (-?[0-9.e-]+)', (re.search(k + r' \{(.*?)\}', blk, re.S) or [None, ''])[1])} if re.search(k + r' \{', blk) else {}
            p, q = g('position'), g('orientation'); qx, qy, qz, qw = (q.get(k, 0.0) for k in 'xyz') if False else (q.get('x', 0.0), q.get('y', 0.0), q.get('z', 0.0), q.get('w', 1.0))
            up = 1 - 2 * (qx * qx + qy * qy)                       # 円柱の軸の z 成分
            return np.array([p.get('x', 0.0), p.get('y', 0.0), p.get('z', 0.0)]), math.degrees(math.acos(max(-1, min(1, up))))
    return None, None

class Arm(Node):
    def __init__(s):
        super().__init__('so101_grasp_check', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        s.js = {}; s.create_subscription(JointState, '/joint_states', lambda m: s.js.update(zip(m.name, m.position)), 10)
        s.pa = s.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        s.pg = s.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
    def go(s, pub, names, q, sec):
        m = JointTrajectory(); m.joint_names = names; p = JointTrajectoryPoint(); p.positions = [float(v) for v in q]
        p.time_from_start = Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9)); m.points = [p]; pub.publish(m); s.wait(sec + 0.3)
    def arm(s, q, sec=2.0): s.go(s.pa, K.ARM, q, sec)
    def path(s, qs, sec):                     # 点の並び(まっすぐ下ろす、上げるため)を、等しい時間で通る
        m = JointTrajectory(); m.joint_names = K.ARM
        for i, q in enumerate(qs, 1):
            p = JointTrajectoryPoint(); p.positions = [float(v) for v in q]; t = sec * i / len(qs)
            p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9)); m.points.append(p)
        s.pa.publish(m); s.wait(sec + 0.3)
    def hand(s, deg, sec=1.0): s.go(s.pg, ['gripper'], [math.radians(deg)], sec)
    def wait(s, sec):
        t0 = s.get_clock().now().nanoseconds
        while (s.get_clock().now().nanoseconds - t0) / 1e9 < sec: rclpy.spin_once(s, timeout_sec=0.02)

def trial(n, d):
    pt = np.array([-0.0092 + d / 2 + GAP, 0.0, -(TOP + H / 2)])          # gripper_link の座標で、円柱の中心にしたい点
    c = np.array([R0, 0.0, H / 2]); zx, xx = np.array([0, 0, 1.0]), np.array([1.0, 0, 0])
    seed = [0, 0.18, 0.29, 1.1, 0.05]
    qs = {}
    for k, dz in [(round(0.06 - 0.01 * i, 3), 0.06 - 0.01 * i) for i in range(7)] + [(round(0.01 * i + 0.001, 3), 0.01 * i) for i in range(1, 7)]:
        q, e, ez, ex = K.ik(c + [0, 0, dz], pt, zx, xx, seed); seed = q; qs[k] = q
        if e > 1e-3 or ez > 1 or ex > 1: return f'腕の計算が合わない(高さ +{dz * 1000:.0f} mm: 位置 {e * 1000:.1f} mm、向き {ez:.1f}°/{ex:.1f}°)'
    down = [qs[round(0.06 - 0.01 * i, 3)] for i in range(7)]; lift = [qs[round(0.01 * i + 0.001, 3)] for i in range(1, 7)]
    qs['上'], qs['下'], qs['持ち上げ'] = down[0], down[-1], lift[-1]
    sh('ign service -s /world/default/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean --timeout 3000 --req \'name: "ring" type: MODEL\'')
    n.hand(100); n.arm(qs['上'], 2.5)
    sdf = ring_sdf(d).replace('"', '\\"')
    sh(f'ign service -s /world/default/create --reqtype ignition.msgs.EntityFactory --reptype ignition.msgs.Boolean --timeout 3000 --req \'sdf: "{sdf}" pose: {{position: {{x: {c[0]} y: {c[1]} z: {c[2] + 0.0005}}}}}\'')
    n.wait(1.0); p0, t0 = pose()
    if p0 is None: return '円柱を出せなかった'
    n.path(down[1:], 2.0); pd, td = pose()
    n.hand(-10, 1.0); n.wait(0.5); g = math.degrees(n.js.get('gripper', 0))
    n.path(lift, 2.0); n.wait(2.0); p1, t1 = pose()
    T = K.fk(qs['持ち上げ']); rel = T[:3, :3].T @ (p1 - T[:3, 3]) if p1 is not None else np.zeros(3)
    n.path(lift[::-1][1:] + [down[-1]], 2.0); n.hand(100, 1.0); n.path(down[::-1][1:], 1.5)
    up = (p1[2] - p0[2]) * 1000
    print('  出した所', np.round(p0 * 1000, 1), '下ろしたあと', np.round(pd * 1000, 1), '持ち上げたあと', np.round(p1 * 1000, 1), flush=True)
    ok = up > 50 and t1 < 15
    return (f'閉じた角度 {g:5.1f}°  下ろしたときに円柱が動いた量 {np.linalg.norm(pd - p0) * 1000:4.1f} mm  持ち上がった高さ {up:6.1f} mm  傾き {t1:4.1f}°  '
            f'円柱の中心(ハンドの座標) x {rel[0] * 1000:5.1f} z {rel[2] * 1000:6.1f}(置いた所 x {pt[0] * 1000:.1f} z {pt[2] * 1000:.1f})  → {"持てた" if ok else "持てない"}')

rclpy.init(); n = Arm()
for _ in range(40): rclpy.spin_once(n, timeout_sec=0.05)
ds = [float(v) for v in sys.argv[1:]] or [30, 35, 40, 45, 50, 58]
for d in ds:
    print(f'外径 {d:.0f} mm: {trial(n, d / 1000)}', flush=True)
n.arm([0, 0, 0, 0, 0], 2.0); rclpy.shutdown()
