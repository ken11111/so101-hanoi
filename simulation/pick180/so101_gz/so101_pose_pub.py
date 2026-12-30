#!/usr/bin/env python3
"""[so101_gz 用] シミュレーションの中のコマ 3個の位置(底の中心、world 座標)を、/hanoi/<コマの名前>(geometry_msgs/PointStamped)として 20Hz で流す。
hanoi_rod/rpiece_pose_pub.py と同じ作り(そのファイルは変えない)で、コマの名前だけを so101_lib.RINGS にした。rosbag に記録して、学習と推論の入力に使う。
  使い方(コンテナの中、シミュレーションの起動中に): python3 /workspace/pick180/so101_gz/so101_pose_pub.py
"""
import subprocess, threading, rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
NAMES = ['ring_l', 'ring_m', 'ring_s']
class Pub(Node):
    def __init__(self):
        super().__init__('so101_ring_pose_pub')
        self.pubs = {n: self.create_publisher(PointStamped, f'/hanoi/{n}', 10) for n in NAMES}
        self.latest = {}
        threading.Thread(target=self.read_gazebo, daemon=True).start()
        self.create_timer(0.05, self.publish)
    def read_gazebo(self):
        p = subprocess.Popen(['ign', 'topic', '-e', '-t', '/world/default/pose/info'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        cur, in_pos, xyz = None, False, {}
        for line in p.stdout:
            s = line.strip()
            if s.startswith('name:'):
                cur = s.split('"')[1] if s.split('"')[1] in self.pubs else None
            elif cur and s == 'position {':
                in_pos, xyz = True, {}
            elif in_pos and s == '}':
                self.latest[cur] = (xyz.get('x', 0.0), xyz.get('y', 0.0), xyz.get('z', 0.0)); in_pos, cur = False, None
            elif in_pos and ':' in s:
                k, v = s.split(':'); xyz[k.strip()] = float(v)
    def publish(self):
        for n, pub in self.pubs.items():
            if n in self.latest:
                m = PointStamped(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = 'world'
                m.point.x, m.point.y, m.point.z = self.latest[n]; pub.publish(m)
rclpy.init(); rclpy.spin(Pub())
