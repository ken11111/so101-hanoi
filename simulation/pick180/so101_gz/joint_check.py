#!/usr/bin/env python3
"""[so101_gz 用] 確認: 6つの関節を、軌道の指令で動かして、実際の角度が指令に届くかを見る。シミュレーションの時刻で数える。
  使い方(コンテナの中): python3 joint_check.py
"""
import math, time, rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
class C(Node):
    def __init__(s):
        super().__init__('so101_joint_check', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        s.js = {}; s.create_subscription(JointState, '/joint_states', lambda m: s.js.update(zip(m.name, m.position)), 10)
        s.pa = s.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        s.pg = s.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
    def send(s, pub, names, q, sec):
        m = JointTrajectory(); m.joint_names = names; p = JointTrajectoryPoint(); p.positions = [float(v) for v in q]
        p.time_from_start = Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9)); m.points = [p]; pub.publish(m)
    def wait(s, sec):
        t0 = s.get_clock().now().nanoseconds; w0 = time.time()
        while (s.get_clock().now().nanoseconds - t0) / 1e9 < sec: rclpy.spin_once(s, timeout_sec=0.05)
        return sec / max(time.time() - w0, 1e-6)
rclpy.init(); n = C()
for _ in range(40): rclpy.spin_once(n, timeout_sec=0.05)
print('関節', sorted(n.js))
tests = [('腕を 0 に', [0, 0, 0, 0, 0], 0.0), ('腕を動かす', [0.5, -0.6, 0.8, 0.6, 1.0], 1.2), ('腕を別の向きへ', [-0.8, 0.4, -0.5, -0.7, -1.2], 0.0), ('戻す', [0, 0, 0, 0, 0], 0.6)]
for name, q, g in tests:
    n.send(n.pa, ARM, q, 2.0); n.send(n.pg, ['gripper'], [g], 1.0); rtf = n.wait(3.0)
    err = [math.degrees(n.js[j] - v) for j, v in zip(ARM + ['gripper'], q + [g])]
    print(f'{name:<8} 実際 − 指令[度] ' + ' '.join(f'{j[:6]} {e:+5.2f}' for j, e in zip(ARM + ['gripper'], err)) + f'  シミュレーションの速さ {rtf:.2f}倍')
rclpy.shutdown()
