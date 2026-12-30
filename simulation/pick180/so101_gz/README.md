# SO-ARM101 の Gazebo モデル(so101_gz)

Gazebo(Ignition Fortress、DART)で SO-ARM101 を動かすためのフォルダ。講義の CRANE+ の環境(`~/airobot_ws`、`table.sdf`、CRANE+ の xacro)は使わず、変えてもいない。

## 元にしたもの

- `so101_new_calib_orig.urdf`、`assets/*.stl`: SO-ARM100 リポジトリ(TheRobotStudio)の `Simulation/SO101`。Apache License 2.0(`LICENSE_SO-ARM100`)。関節の 0 は動く範囲の中央(LeRobot の較正に合わせた版)
- ハンドの当たりの形: MuJoCo Menagerie の `robotstudio_so101` の当たり(凸な部品と箱)を、`make_jaw_boxes.py` で箱の並びにしたもの(`config/jaw_boxes.json`)

## ファイル

| ファイル | 中身 |
|---|---|
| `gen_urdf.py` | 元の URDF から `so101_gz.urdf` を作る(コンテナの中で `python3 gen_urdf.py > so101_gz.urdf`)。世界に固定、形のパス、当たりを箱に、関節の力 2.94 N·m・速さ 4.7 rad/s、減衰と摩擦、ros2_control |
| `so101_gz.urdf` | 作った URDF。直接書き換えない |
| `config/controllers.yaml` | 腕 5関節(`arm_controller`)とハンド(`gripper_controller`)の軌道のコントローラー |
| `worlds/so101_world.sdf` | 床と明かりだけのワールド |
| `launch/so101_gz.launch.py` | 起動(Gazebo、robot_state_publisher、時刻の橋渡し、モデルを出す、コントローラー) |
| `so101_kin.py` | 腕の計算(URDF から順運動学、数値の逆運動学) |
| `joint_check.py` | 確認: 6関節が指令に届くか |
| `grasp_check.py` | 確認: 床の円柱を上からつかんで持ち上げられるか(外径を引数で) |

## 使い方(コンテナの中)

```
source /opt/ros/humble/setup.bash
ros2 launch /workspace/pick180/so101_gz/launch/so101_gz.launch.py      # 画面は http://localhost:6080(DISPLAY=:0 で起動したとき)
python3 /workspace/pick180/so101_gz/joint_check.py
python3 /workspace/pick180/so101_gz/grasp_check.py 30 35 40
```

CRANE+ のシミュレーションと同時には動かさない。

## 確かめたこと(2026-11-20)

- 6関節とも、指令に届いた(誤差 0.01° 未満。物を持っていないとき)。シミュレーションの速さは実時間の 0.98〜0.99倍
- 円柱(高さ 46 mm、40 g、摩擦 0.4)を、土台から 0.20 m の床から 60 mm 持ち上げた結果は `logs/grasp_check_1120.out`
- 腕の当たりの形は付けていない(ハンドだけ)。棒や台座に腕が当たるかは、まだ見られない
- 台座は動かない物(static)として作った。実機の台座は固定していないので、つかむとき・当たるときに台座が動くことは、ここでは出ない
