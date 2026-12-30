#!/bin/bash
# [so101_gz 用] SO-ARM101 の Gazebo を起動し直す(WSL 側で実行)。CRANE+ のシミュレーションが動いていたら止める。最後に READY か NG を出す。
#   画面は http://localhost:6080。起動の記録は logs/launch_<日時>.log
cd "$(dirname "$0")"
C=pai_ros2_gpu
dx() { docker exec -u ubuntu $C bash -lc "$1"; }
SIM="[r]os2 launch|[i]gn gazebo|[r]obot_state_publisher|[p]arameter_bridge|[s]pawner|[r]piece_pose_pub.py|[p]iece_pose_pub.py|[m]ove_group"
dx "pkill -INT -f '[r]os2 launch'" >/dev/null 2>&1
for i in $(seq 1 10); do dx "pgrep -f '$SIM' >/dev/null" || break; sleep 2; done
dx "pkill -KILL -f '$SIM'" >/dev/null 2>&1; sleep 2
L=logs/launch_$(date +%m%d_%H%M%S).log
docker exec -d -u ubuntu -e DISPLAY=:0 $C bash -lc "source /opt/ros/humble/setup.bash; ros2 launch /workspace/pick180/so101_gz/launch/so101_gz.launch.py > /workspace/pick180/so101_gz/$L 2>&1"
for i in $(seq 1 40); do grep -aq "Configured and activated gripper_controller" $L 2>/dev/null && break; sleep 3; done
n=$(grep -ac "Configured and activated" $L)
[ "$n" = 3 ] && echo "READY ($L)" || { echo "NG (動き出したコントローラー $n/3、$L)"; exit 1; }
