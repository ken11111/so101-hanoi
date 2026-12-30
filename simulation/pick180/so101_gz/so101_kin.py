#!/usr/bin/env python3
"""[so101_gz 用] SO-ARM101 の腕の計算(URDF から順運動学、数値で逆運動学)。numpy だけを使う。
  fk(q) → gripper_link の位置と向き(4×4)。q は腕 5関節 [shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll][rad]
  ik(p_world, point_in_gripper, z_axis, x_axis, q0) → 「gripper_link の座標で point_in_gripper の点」を p_world に置き、
     gripper_link の z 軸を z_axis に、x 軸(ハンドの閉じる向き。固定の指は −x 側)を x_axis に近づける q
"""
import math, xml.etree.ElementTree as ET
import numpy as np
URDF = '/workspace/pick180/so101_gz/so101_gz.urdf'
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']

def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])

def axis_rot(a, t):
    a = np.asarray(a, float) / np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K

def _chain(path=URDF, tip='gripper_link'):
    r = ET.parse(path).getroot(); by_child = {j.find('child').get('link'): j for j in r.findall('joint')}
    out = []; l = tip
    while l in by_child:
        j = by_child[l]; o = j.find('origin'); xyz = [float(v) for v in o.get('xyz', '0 0 0').split()]; ang = [float(v) for v in o.get('rpy', '0 0 0').split()]
        ax = j.find('axis'); out.append((j.get('name'), j.get('type'), np.array(xyz), rpy(*ang), np.array([float(v) for v in ax.get('xyz').split()]) if ax is not None else None))
        l = j.find('parent').get('link')
    return out[::-1]
CHAIN = _chain()
LIM = {}
for j in ET.parse(URDF).getroot().findall('joint'):
    lim = j.find('limit')
    if lim is not None: LIM[j.get('name')] = (float(lim.get('lower')), float(lim.get('upper')))

def fk(q):
    T = np.eye(4); qd = dict(zip(ARM, q))
    for name, typ, xyz, R, ax in CHAIN:
        A = np.eye(4); A[:3, :3] = R; A[:3, 3] = xyz; T = T @ A
        if typ == 'revolute':
            B = np.eye(4); B[:3, :3] = axis_rot(ax, qd[name]); T = T @ B
    return T

import os
IK_STOP = float(os.environ.get('IK_STOP', 0))   # >0: 1回の更新がこの量[rad]より小さくなったら止める(0 は今までと同じ)
def ik(p_world, pt, z_axis, x_axis, q0=None, w_ori=0.05, iters=300, w_x=None):
    w_x = w_ori if w_x is None else w_x
    q = np.array(q0 if q0 is not None else [0, 0, 0, 0, 0], float)
    lo = np.array([LIM[n][0] for n in ARM]); hi = np.array([LIM[n][1] for n in ARM])
    def err(q):
        T = fk(q); p = T[:3, :3] @ pt + T[:3, 3]
        return np.concatenate([p - p_world, w_ori * (T[:3, 2] - z_axis), w_x * (T[:3, 0] - x_axis)])
    for _ in range(iters):
        e = err(q)
        if np.linalg.norm(e[:3]) < 2e-4 and np.linalg.norm(e[3:]) < max(w_ori, w_x) * 0.01: break
        J = np.zeros((9, 5)); h = 1e-6
        for k in range(5):
            dq = np.zeros(5); dq[k] = h; J[:, k] = (err(q + dq) - e) / h
        qn = np.clip(q - np.linalg.solve(J.T @ J + 1e-6 * np.eye(5), J.T @ e), lo, hi)
        if IK_STOP > 0 and np.abs(qn - q).max() < IK_STOP: q = qn; break   # もう動かない(向きは全部は合わないので、上の条件では止まらず毎回 iters 回まで回っていた。2026-11-27)
        q = qn
    T = fk(q); p = T[:3, :3] @ pt + T[:3, 3]
    return q, np.linalg.norm(p - p_world), math.degrees(math.acos(max(-1, min(1, T[:3, 2] @ z_axis)))), math.degrees(math.acos(max(-1, min(1, T[:3, 0] @ x_axis))))
