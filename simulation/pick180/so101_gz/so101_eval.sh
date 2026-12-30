#!/bin/bash
# [so101_gz 用] モデルの評価: 7条件 × 2回(最初の条件だけ始めの位置のばらつきなし、ほかは ±5 mm)。CRANE+ の reval_models.sh / corr_eval.sh と同じ数え方。
#   使い方: ./so101_eval.sh モデル名(例 so101_b64) [印=a]     WSL 側で実行する(シミュレーションと so101_pose_pub.py の起動中に)
#   RESTART_EACH=1 なら、条件ごとにシミュレーションを起こし直す(ハンドが動かなくなったまま続けないため。2026-11-21)
#   追加の引数は環境変数 INFER_ARGS で渡す(例 INFER_ARGS=--rel)。TRIALS=5 で条件ごとの回数を変える(既定 2。2026-12-01)
#   記録: logs/infer_<モデル名>_<印>_<元>_<先>.log、traces/<モデル名>_<印>_<元>_<先>/。すでにある記録は上書きせずに飛ばす
#   2026-12-04: 推論の実行に ulimit -c 0 を足した(終わるたびに core が約 2 GB 出て、ディスクが一杯になり評価が止まったため)
cd "$(dirname "$0")"; m=$1; tag=${2:-a}; mkdir -p logs traces
PIX="source /opt/ros/humble/setup.bash; cd ~/pai_training && ~/.pixi/bin/pixi run --manifest-path ~/pai_training/pyproject.toml -e gpu python -u"
run() {
  local log=logs/infer_${m}_${tag}_$1_$2.log
  [ -e $log ] && { echo "$log がすでにある"; return; }
  if [ -n "$RESTART_EACH" ]; then docker exec -u ubuntu pai_ros2_gpu bash -lc "pkill -f [s]o101_pose_pub.py"; for r in 1 2 3; do ./sim_restart.sh | grep -q READY && break; [ $r = 3 ] && { echo "シミュレーションが 3回とも起動しなかった。止める"; exit 1; }; done; docker exec -d -u ubuntu pai_ros2_gpu bash -lc "source /opt/ros/humble/setup.bash; python3 /workspace/pick180/so101_gz/so101_pose_pub.py > /tmp/so101_pose_pub.log 2>&1"; sleep 10; fi
  docker exec -u ubuntu pai_ros2_gpu bash -lc "ulimit -c 0; ${SIM_ENV:+export $SIM_ENV; }$PIX /workspace/pick180/so101_gz/so101_infer.py --model-path ~/checkpoints/train/hanoi_$m --trials ${TRIALS:-2} --src $1 --dst $2 --jitter $3 $INFER_ARGS --trace /workspace/pick180/so101_gz/traces/${m}_${tag}_$1_$2" > $log 2>&1
  echo "[$1 -> $2 jit $3] $(grep -a RESULT $log | cut -c1-120)"
}
run -60 60 0
for sd in "60 -60" "-60 0" "0 -60" "60 0" "0 60" "-60 60"; do read -r a b <<< "$sd"; [ "$a $b" = "-60 60" ] && { tag=${tag}j; }; run $a $b 5; done
echo "全部終了 $(date '+%F %T')"
