#!/bin/bash
# [so101_gz 用] (2026-11-29) ずれを入れた評価。so101_eval.sh と同じ 7条件 × 2回を、PERT(so101_infer.py のずれ)を入れて行う。CRANE+ の hanoi_rod/pert_eval.sh と同じ数え方
#   使い方: ./so101_pert_eval.sh モデル名 印 PERT [印 PERT ...]    例: ./so101_pert_eval.sh so101_g3a_en0_b64 n5 "noise=5" d02 "delay=0.2"
#   記録: logs/infer_<モデル名>_p<印>_<元>_<先>.log(so101_eval.sh の印に p<印> を使う)。すでにある記録は上書きせず飛ばす。RESTART_EACH・INFER_ARGS・SIM_ENV は so101_eval.sh と同じ
cd "$(dirname "$0")"; m=$1; shift; ARGS=("$@")
for ((i = 0; i + 1 < ${#ARGS[@]}; i += 2)); do      # set -- は使わない(CRANE+ の pert_eval.sh で、残りの引数が消えた)
  tag=${ARGS[i]} pert=${ARGS[i+1]}
  echo "== $tag ($pert) 開始 $(date '+%F %T')"
  SIM_ENV="${SIM_ENV} PERT=$pert" ./so101_eval.sh "$m" "p$tag" | grep -a -v "^全部終了"
  echo "== $tag 終了 $(date '+%F %T')"
done
echo "全部終了 $(date '+%F %T')"
