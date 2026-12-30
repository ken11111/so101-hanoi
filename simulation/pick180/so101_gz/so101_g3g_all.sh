#!/bin/bash
# [so101_gz 用] (2026-12-09) so101_g3f_all.sh を元に。g3g: 摩擦をばらつかせたお手本(PLAN.md (j))。
#   - お手本: g3e のお手本の設定で、大の置き方だけ PLACE_OFS を引数 $1 にする((i) の決め方で ofs か ofsz)。PLACE_FIXED(g3f の表)は使わない(表は元の置き方の μ 0.4 で作ったため)
#   - μ 0.2 / 0.3 / 0.4 / 0.6 / 0.8 ごとにシミュレーションを起こし直し(RING_SDF=_g3mu02/_g3mu03/_g3/_g3mu06/_g3mu08)、成功 6 回ずつ、計 30 回
#   - μ ごとの bag(~/dataset/rosbags/so101_hanoi_g3g_mu<μ>)を、名前の頭に mu<μ>_ を付けたリンクで 1 つのフォルダ(so101_hanoi_g3g)にまとめてから変換する(元の bag は動かさない)
#   - 学習は g3f と同じ(base 60000 → b64 60000、env_norm=1)。評価は g3f と同じ設定で μ 0.4(v0)/ 0.2(fr02)/ 0.8(fr08)の 7 条件 × 2 回
#   使い方: setsid nohup ./so101_g3g_all.sh 'ring_l:0:-2.0,ring_m:1.0:0' > logs/g3g_all.out 2>&1 < /dev/null &
cd "$(dirname "$0")"; M=so101_g3g_en0; D=so101_hanoi_g3g_rel; B=so101_hanoi_g3g; OFS="$1"
[ -n "$OFS" ] || { echo "PLACE_OFS を引数に"; exit 1; }
DEMO_ENV="R_ROD=0.28 GAP_S=0.006 PLACE_OFS=$OFS HOME_Q=0,-1.72,1.65,0.6,0 VIA_UP=60 NO_IDLE=1 OPEN_WITH_PATH=1 PICK_SPEED=40 CARRY_SPEED=25 END_Z=0.180 END_STILL=0.3 GAP_XM=0.0025 GAP_L=0.004 LIFT_DT=0.4 CARRY_SEC=4.5 CHECK_MM=7 PICK_FIX=0 PLACE_HOLD=1.0 PLACE_CLEAR=20 CLEAR_YAW=1 IK_STOP=1e-9 CARRY_FIX_N=1 GRIP_WAIT=0.5 DESC_STEP=20 TRACE_DIR=1"
EVAL_BASE="R_ROD=0.28 RING_SDF=_g3 GAP_S=0.006 PLACE_OFS=ring_l:1.8:-1.8,ring_m:1.0:0 HOME_Q=0,-1.72,1.65,0.6,0 VIA_UP=60 NO_IDLE=1 OPEN_WITH_PATH=1 PICK_SPEED=40 CARRY_SPEED=25 END_Z=0.180 END_STILL=0.3 GAP_XM=0.0025 GAP_L=0.004 LIFT_DT=0.4 CARRY_SEC=4.5 CHECK_MM=7 PICK_FIX=0 PLACE_HOLD=1.0 PLACE_CLEAR=20 CLEAR_YAW=1 IK_STOP=1e-9 CARRY_FIX_N=1 GRIP_WAIT=0.5 DESC_STEP=20 TRACE_RINGS=1 FILT=ma=8"
PIX="source /opt/ros/humble/setup.bash; cd ~/pai_training && ~/.pixi/bin/pixi run --manifest-path ~/pai_training/pyproject.toml -e gpu python -u"
dx() { docker exec -u ubuntu pai_ros2_gpu bash -lc "ulimit -c 0; $1"; }
MUS="02 03 04 06 08"
for f in logs/demos_g3g.log logs/train_${M}_base.log logs/train_${M}_b64.log logs/eval_${M}_b64_v0.out logs/eval_${M}_b64_fr02.out logs/eval_${M}_b64_fr08.out; do [ -e $f ] && { echo "$f がすでにある"; exit 1; }; done
dx "ls -d ~/dataset/rosbags/${B} ~/dataset/rosbags/${B}_mu* ~/dataset/lerobot_dataset/$D ~/checkpoints/train/hanoi_${M}_base 2>/dev/null" | grep -q . && { echo "保存先がすでにある"; exit 1; }
echo "お手本 開始 PLACE_OFS=$OFS $(date '+%F %T')"
for mu in $MUS; do
  S=_g3mu$mu; [ $mu = 04 ] && S=_g3
  dx "pkill -f [s]o101_pose_pub.py"
  for r in 1 2 3; do ./sim_restart.sh | grep -q READY && break; [ $r = 3 ] && { echo "シミュレーションが 3回とも起動しなかった。止める"; exit 1; }; done
  docker exec -d -u ubuntu pai_ros2_gpu bash -lc "source /opt/ros/humble/setup.bash; python3 /workspace/pick180/so101_gz/so101_pose_pub.py > /tmp/so101_pose_pub.log 2>&1"; sleep 10
  echo "== μ $mu 開始 $(date '+%F %T')" | tee -a logs/demos_g3g.log
  dx "source /opt/ros/humble/setup.bash; cd /workspace/pick180/so101_gz; export RING_SDF=$S $DEMO_ENV; python3 -u so101_demos.py 6 ~/dataset/rosbags/${B}_mu$mu 2>&1 | grep --line-buffered -av '^\[' >> logs/demos_g3g.log"
  grep -a "done:" logs/demos_g3g.log | tail -1
  n=$(dx "ls ~/dataset/rosbags/${B}_mu$mu | grep -c _m7"); echo "μ $mu 成功した回: $n"; [ "$n" -ge 6 ] || { echo "μ $mu のお手本が 6 回に届かない。止める"; exit 1; }
done
dx "mkdir ~/dataset/rosbags/$B && for mu in $MUS; do for e in ~/dataset/rosbags/${B}_mu\$mu/s*_m*; do ln -s \$e ~/dataset/rosbags/$B/mu\${mu}_\$(basename \$e); done; done; ls ~/dataset/rosbags/$B | wc -l"
dx "export R_ROD=0.28; $PIX /workspace/pick180/so101_gz/so101_convert_rel.py ~/dataset/rosbags/$B ~/dataset/lerobot_dataset/$D" > logs/convert_$D.log 2>&1
grep -a "Dataset saved" logs/convert_$D.log || { echo "変換に失敗"; exit 1; }
echo "お手本と変換まで終了 $(date '+%F %T')"
dx "pkill -INT -f '[r]os2 launch'; pkill -f '[s]o101_pose_pub.py'"; sleep 15; dx "pkill -KILL -f '[i]gn gazebo|[r]obot_state_publisher|[p]arameter_bridge'"; sleep 3
dx "$PIX /workspace/pick180/so101_gz/so101_train.py ${M}_base steps=60000 batch=16 data=$D save_every=20000 env_norm=1" > logs/train_${M}_base.log 2>&1
grep -a -q "policy saved to" logs/train_${M}_base.log || { echo "${M}_base の学習に失敗"; exit 1; }
dx "$PIX /workspace/pick180/so101_gz/so101_train.py ${M}_b64 steps=60000 batch=64 init=~/checkpoints/train/hanoi_${M}_base data=$D save_every=20000 env_norm=1" > logs/train_${M}_b64.log 2>&1
grep -a -q "policy saved to" logs/train_${M}_b64.log || { echo "${M}_b64 の学習に失敗"; exit 1; }
echo "学習まで終了 $(date '+%F %T')"
dx "export R_ROD=0.28; $PIX /workspace/pick180/so101_gz/logs/dbg_offline_pred.py ${M}_b64 $D" 2>&1 | grep -a "見本\|予測\|episodes" > logs/dbg_offline_pred_${M}_b64.out
for v in v0:_g3 fr02:_g3mu02 fr08:_g3mu08; do
  tg=${v%%:*}; export SIM_ENV="${EVAL_BASE/RING_SDF=_g3/RING_SDF=${v#*:}}"
  RESTART_EACH=1 INFER_ARGS="--rel --ensemble 0.0 --repeat 2" ./so101_eval.sh ${M}_b64 $tg > logs/eval_${M}_b64_$tg.out 2>&1
  ok=$(grep -a "RESULT" logs/eval_${M}_b64_$tg.out | sed -E 's/.*: ([0-9]+)\/2 回成功.*/\1/' | awk '{s+=$1} END {print s+0}'); echo "評価 $tg 終了 $(date '+%F %T')  7条件×2回の成功: $ok/14"
done
dx "pkill -INT -f '[r]os2 launch'; pkill -f '[s]o101_pose_pub.py'"
echo "g3g 全部終了 $(date '+%F %T')"
