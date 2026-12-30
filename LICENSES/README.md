# 使った物とライセンス

| 物 | 場所 | ライセンス | 変えた所 |
|---|---|---|---|
| SO-ARM100 の腕の形・URDF(TheRobotStudio) | `simulation/pick180/so101_gz/assets/`、`so101_new_calib_orig.urdf`、`robot/gui/assets/` | Apache 2.0 | URDF に当たりの形・摩擦・制御の設定を足した。画面用は形を粗くした |
| MuJoCo Menagerie の robotstudio_so101 | `config/jaw_boxes.json`(手の当たりの形の元) | Apache 2.0 | 箱の並びに直した |
| LeRobot(Hugging Face) | 含めていない(学習で呼び出す) | Apache 2.0 | — |
| Gazebo、ROS 2、ONNX Runtime、pyserial、egui など | 含めていない(入れて使う) | それぞれのライセンス | — |
