# [so101_gz 用] 学習データの項目。1手(コマ1個を運ぶ動き)を1エピソードにする。hanoi_rod/rhanoi_features.py と同じ考え方で、関節を SO-ARM101 の 6個にしたもの。
# observation.state: 関節の角度(/joint_states)。shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper
# observation.environment_state: 8個。運ぶコマの今の位置と、置く目標の位置(どちらも土台の回る軸から見た 角度[rad]、距離[m]、床からの底の高さ[m])、
#   動き始めてからの時間[秒]、運ぶコマの外の半径[m]
features = {
    "observation.state": {"dtype": "float32", "shape": (6,), "names": ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]},
    "observation.environment_state": {"dtype": "float32", "shape": (8,), "names": ["piece_th", "piece_r", "piece_z", "goal_th", "goal_r", "goal_z", "time_s", "piece_radius"]},
    "action": {"dtype": "float32", "shape": (6,), "names": ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]},
}
robot_type = "so101"
repo_id = "so101_hanoi"
task_name = "hanoi_one_move"
