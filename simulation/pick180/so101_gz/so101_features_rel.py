# [so101_gz 用] so101_features.py に、運ぶコマの「手の始めの、棒の中心からのずれ」2個を足したもの(2026-11-21)。
# 足した 2個: start_dr(土台の回る軸から見て外向きのずれ[m])、start_dt(横向きのずれ[m]、角度のずれ × 距離)。1手の間は同じ値
from so101_features import features as _f, robot_type, task_name
import copy
features = copy.deepcopy(_f)
features["observation.environment_state"] = {"dtype": "float32", "shape": (10,), "names": _f["observation.environment_state"]["names"] + ["start_dr", "start_dt"]}
repo_id = "so101_hanoi_rel"
