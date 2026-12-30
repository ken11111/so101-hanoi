# シミュレーション(Gazebo)

`simulation/` をコンテナの `/workspace` に載せて使う。台本の中のパスは `/workspace/pick180/so101_gz` を前提にしている。

## 要る物
- Docker のイメージ `airobotbook/ros2-desktop-ai-robot-book-humble`(ROS 2 Humble、Gazebo Fortress)
- 学習と推論: LeRobot の入った Python の環境。台本は `~/pai_training` の pixi の環境を呼ぶ([matsuolab/pai_training](https://github.com/matsuolab/pai_training))
- `run_pai_container.sh` は WSL2 + NVIDIA GPU 用。コンテナの名前は `PAI_CONTAINER=pai_ros2_gpu` で作る

## 流れ(使ったモデル g3g)
| 段 | 台本 |
|---|---|
| 1. 起動 | `sim_restart.sh`、`so101_pose_pub.py`(コマの位置を流す) |
| 2. お手本(30 回・210 手) | `so101_demos.py` |
| 3. 変換 | `so101_convert_rel.py` |
| 4. 学習(ACT、12 万ステップ) | `so101_train.py` |
| 5. 評価 | `so101_eval.sh`(中で `so101_infer.py`) |
| 1〜5 をまとめて | `so101_g3g_all.sh` |
| 推論の設定の探索(CEM) | `logs/rl_b_cem.py` |
| 放した後の補正(PPO。実機では使っていない) | `so101_residual2.py`、`logs/rl_c_train.py` |
| 実機用に変換 | `../robot/tools/export_onnx.py` |

## 元にした物
腕の形と URDF は SO-ARM100(Apache 2.0)、手の当たりの形は MuJoCo Menagerie の `robotstudio_so101`(Apache 2.0)から作った。`so101_gz.urdf` は `gen_urdf.py` が元の URDF から作った物(当たりの形・摩擦・制御の設定を足した)。
