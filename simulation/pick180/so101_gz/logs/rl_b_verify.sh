#!/bin/bash
# 強化学習の B の確かめ(2026-12-05、PLAN.md「強化学習の B」)。CEM の最後の分布の平均(FILT ma=8、--ensemble 0.0、--repeat 2)を、雑音なし・2 mm・5 mm の 7条件 × 2 回で
#   比べる相手: 今の値の評価(印 a、12条件の pn2・pn5)。SIM_ENV は logs/pert_g3e.sh と同じ + TRACE_RINGS=1 FILT=ma=8
cd "$(dirname "$0")/.."; M=so101_g3e_en0_b64
export SIM_ENV="R_ROD=0.28 RING_SDF=_g3 GAP_S=0.006 PLACE_OFS=ring_l:1.8:-1.8,ring_m:1.0:0 HOME_Q=0,-1.72,1.65,0.6,0 VIA_UP=60 NO_IDLE=1 OPEN_WITH_PATH=1 PICK_SPEED=40 CARRY_SPEED=25 END_Z=0.180 END_STILL=0.3 GAP_XM=0.0025 GAP_L=0.004 LIFT_DT=0.4 CARRY_SEC=4.5 CHECK_MM=7 PICK_FIX=0 PLACE_HOLD=1.0 PLACE_CLEAR=20 CLEAR_YAW=1 IK_STOP=1e-9 CARRY_FIX_N=1 GRIP_WAIT=0.5 DESC_STEP=20 TRACE_RINGS=1 FILT=ma=8"
[ -e logs/rl_b_verify.out ] && { echo "logs/rl_b_verify.out がすでにある"; exit 1; }
RESTART_EACH=1 INFER_ARGS="--rel --ensemble 0.0 --repeat 2" ./so101_pert_eval.sh $M rlbn0 "" rlbn2 "noise=2" rlbn5 "noise=5" > logs/rl_b_verify.out 2>&1
