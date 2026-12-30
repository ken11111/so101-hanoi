#!/usr/bin/env python3
"""[so101_gz 用] so101_convert.py と同じ。違いは、環境の値に「手の始めの、コマの棒の中心からのずれ」2個を足すこと(so101_features_rel.py)。
so101_demos.py で記録した rosbag(1手ごと)を、LeRobot のデータセットに変換する。hanoi_rod/rhanoi_convert.py と同じ作り(そのファイルは変えない)。
  使い方(コンテナの中、pixi の環境で): python so101_convert.py [rosbag のフォルダ=~/dataset/rosbags/so101_hanoi] [出力先=~/dataset/lerobot_dataset/so101_hanoi]
- 1手の記録を 1エピソードにする。始まりは最初の指令、終わりは記録の終わり。そのあと最後の状態を HOLD 秒ぶん足す
- observation.state: 関節の角度 6個 / action: 関節への指令 6個(so101_features.py の順)
- observation.environment_state: 運ぶコマの今の位置(土台の回る軸から見た角度、距離、底の高さ)、置く目標の位置(同じ)、動き始めてからの時間[秒]、運ぶコマの半径[m]
- meta.json の success が false の記録は使わない。出力先がすでにあれば、上書きせずに止まる
"""
import json, math, os, sys
from pathlib import Path
import numpy as np, torch
from rosbags.rosbag2 import Reader
from rosbags.serde import deserialize_cdr
from lerobot.common.datasets.lerobot_dataset import LeRobotDataset
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import so101_features_rel as F
BAGS = Path(os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/dataset/rosbags/so101_hanoi'))
OUT = Path(os.path.expanduser(sys.argv[2] if len(sys.argv) > 2 else '~/dataset/lerobot_dataset/so101_hanoi_rel'))
FPS, HOLD = 20, 2.0
R_ROD = float(os.environ.get('R_ROD', 0.25))   # 2026-11-29: 棒の距離を so101_lib と同じ環境変数で(28 cm の見本のため)。既定は今までと同じ
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
ARM_T, GRIP_T = '/arm_controller/joint_trajectory', '/gripper_controller/joint_trajectory'
def hold(times, values, target):
    idx = np.clip(np.searchsorted(times, target, side='right') - 1, 0, len(times) - 1); return np.asarray(values)[idx]
def start_off(th, r):
    a = round(math.degrees(th) / 60) * 60; return [r - R_ROD, r * (th - math.radians(a))]   # 棒は回る軸から R_ROD(既定 0.25 m)、-60/0/60°
def polar(x, y, pan): return [math.atan2(y - pan[1], x - pan[0]), math.hypot(x - pan[0], y - pan[1])]
def read(ep, piece_topic, pan):
    js, arm, grip, pos = [], [], [], []
    with Reader(ep) as r:
        conns = [c for c in r.connections if c.topic in ('/joint_states', ARM_T, GRIP_T, piece_topic)]
        for c, t, raw in r.messages(connections=conns):
            m = deserialize_cdr(raw, c.msgtype)
            if c.topic == '/joint_states':
                d = dict(zip(m.name, m.position)); js.append((t, [d[j] for j in ARM] + [d['gripper']]))
            elif c.topic == ARM_T and m.points:
                d = dict(zip(m.joint_names, m.points[0].positions)); arm.append((t, [d[j] for j in ARM]))
            elif c.topic == GRIP_T and m.points:
                grip.append((t, m.points[0].positions[0]))
            elif c.topic == piece_topic:
                pos.append((t, polar(m.point.x, m.point.y, pan) + [m.point.z]))
    return [(np.array([t for t, _ in x]), np.array([v for _, v in x])) for x in (js, arm, grip, pos)]
if OUT.exists(): sys.exit(f'出力先 {OUT} がすでにある。別の名前にするか、先に名前を変えて残すこと')
eps = sorted(p for p in BAGS.iterdir() if (p / 'meta.json').exists())
ds = LeRobotDataset.create(repo_id=F.repo_id, fps=FPS, root=OUT, robot_type=F.robot_type, features=F.features, use_videos=True)
n_ep = n_fr = 0
for ep in eps:
    meta = json.load(open(ep / 'meta.json'))
    if not meta['success']: continue
    pan = meta['pan_xy']
    (jt, jv), (at, av), (gt, gv), (pt, pv) = read(ep, f"/hanoi/{meta['piece']}", pan)
    if min(len(jt), len(at), len(gt), len(pt)) == 0: print(f'{ep.name}: 記録が欠けているので使わない'); continue
    t0, t1 = max(at[0], jt[0], pt[0]), min(jt[-1], pt[-1])
    n = int((t1 - t0) * FPS / 1e9) + 1; tt = t0 + (np.arange(n) * 1e9 / FPS).astype(np.int64)
    state, act = hold(jt, jv, tt), np.hstack([hold(at, av, tt), hold(gt, gv, tt).reshape(-1, 1)])
    piece = hold(pt, pv, tt); gx, gy = meta['goal_xy']; goal = polar(gx, gy, pan) + [meta['goal_z']]
    so = start_off(piece[0][0], piece[0][1])
    idx = list(range(n)) + [n - 1] * int(HOLD * FPS)
    for k, i in enumerate(idx):
        env = np.r_[piece[i], goal, k / FPS, meta['radius'], so]
        ds.add_frame({'observation.state': torch.tensor(state[i], dtype=torch.float32), 'observation.environment_state': torch.tensor(env, dtype=torch.float32),
                      'action': torch.tensor(act[i], dtype=torch.float32), 'task': F.task_name})
    ds.save_episode(); n_ep += 1; n_fr += len(idx)
    if n_ep % 20 == 0: print(f'{n_ep} エピソード変換({ep.name}、{n / FPS:.1f}秒)', flush=True)
print(f'Dataset saved to: {OUT} ({n_ep} エピソード、{n_fr} フレーム)')
