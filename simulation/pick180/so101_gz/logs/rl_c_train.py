#!/usr/bin/env python3
"""強化学習の C(2026-12-05、PLAN.md「強化学習の C」案 1): 補正の方策を PPO で学ぶ回し役。WSL 側の python3(numpy なし)で、so101_gz から:
  setsid nohup python3 -u logs/rl_c_train.py <名前> [<更新の回数 100>] [<1 更新の回数 2>] > logs/rl_c_<名前>.out 2>&1 < /dev/null & disown
- 1 更新 = 1 条件(6 つの向きを順に)× 2 回(7 手のハノイ、始めのばらつき 5 mm、雑音なし)。実行ごとにシミュレーションを起こし直す
- 推論は B の値(FILT ma=8、--ensemble 0.0、--repeat 2)+ RESID=<重み>(揺らぎあり)。そのあと so101_residual.py update で次の重みを作る
- 記録: logs/rlc/<名前>_it<NNN>_<元>_<先>.log、traces/rlc/<名前>_it<NNN>_<元>_<先>/(rz/ に決定の記録)、重み ~/checkpoints/rlc/<名前>/iter<NNN>.pt、
  更新ごとの数字 logs/rlc/<名前>_train.csv。iter<NNN+1>.pt がもうある更新は飛ばす(途中から続けられる)
- 止める条件: 直近 5 更新(10 回)の回の成功が 7 回未満
- 2026-12-06: 環境変数 RESID_MOD で学ぶ側を選ぶ(既定 so101_residual.py = rlc1 と同じ。rlc2 は so101_residual2.py)"""
import csv, os, re, subprocess, sys, time
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); os.chdir(HERE)
C = 'pai_ros2_gpu'; WS = '/workspace/pick180/so101_gz'; MODEL = '~/checkpoints/train/hanoi_so101_g3e_en0_b64'
SIM_ENV = ('R_ROD=0.28 RING_SDF=_g3 GAP_S=0.006 PLACE_OFS=ring_l:1.8:-1.8,ring_m:1.0:0 HOME_Q=0,-1.72,1.65,0.6,0 VIA_UP=60 NO_IDLE=1 OPEN_WITH_PATH=1 '
           'PICK_SPEED=40 CARRY_SPEED=25 END_Z=0.180 END_STILL=0.3 GAP_XM=0.0025 GAP_L=0.004 LIFT_DT=0.4 CARRY_SEC=4.5 CHECK_MM=7 PICK_FIX=0 PLACE_HOLD=1.0 '
           'PLACE_CLEAR=20 CLEAR_YAW=1 IK_STOP=1e-9 CARRY_FIX_N=1 GRIP_WAIT=0.5 DESC_STEP=20')   # logs/pert_g3e.sh・rl_b_cem.py と同じ
PIX = 'source /opt/ros/humble/setup.bash; cd ~/pai_training && ~/.pixi/bin/pixi run --manifest-path ~/pai_training/pyproject.toml -e gpu python -u'
NAME = sys.argv[1]; ITERS = int(sys.argv[2]) if len(sys.argv) > 2 else 100; TRIALS = int(sys.argv[3]) if len(sys.argv) > 3 else 2
CONDS = [(-60, 60), (60, 0), (0, -60), (-60, 0), (60, -60), (0, 60)]
MOD = os.environ.get('RESID_MOD', 'so101_residual.py'); CK = f'/home/ubuntu/checkpoints/rlc/{NAME}'; CSV = f'logs/rlc/{NAME}_train.csv'
os.makedirs('logs/rlc', exist_ok=True); os.makedirs('traces/rlc', exist_ok=True); os.makedirs('traces/rlc_failed', exist_ok=True)
def sh(cmd, out=None, timeout=None):
    with (open(out, 'w') if out else open(os.devnull, 'w')) as f:
        return subprocess.run(['bash', '-c', cmd], stdout=f if out else subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=timeout)
def dx(c, **k): return sh(f'docker exec -u ubuntu {C} bash -lc "{c}"', **k)
def exists(p): return dx(f'test -f {p}').returncode == 0
def restart():
    dx('pkill -f [s]o101_pose_pub.py')
    for _ in range(3):
        r = sh('./sim_restart.sh')
        if 'READY' in (r.stdout or ''): break
    else: print('シミュレーションが 3 回とも起動しなかった。止める', flush=True); sys.exit(1)
    sh(f'docker exec -d -u ubuntu {C} bash -lc "source /opt/ros/humble/setup.bash; python3 {WS}/so101_pose_pub.py > /tmp/so101_pose_pub.log 2>&1"'); time.sleep(10)
def run(it, a, b):
    tag = f'{NAME}_it{it:03d}_{a}_{b}'; log = f'logs/rlc/{tag}.log'
    for attempt in (1, 2, 3):
        if os.path.exists(log) and 'RESULT' in open(log, errors='ignore').read(): return tag
        if os.path.exists(log):
            os.rename(log, f'{log}.fail{attempt}')
            if os.path.isdir(f'traces/rlc/{tag}'): os.rename(f'traces/rlc/{tag}', f'traces/rlc_failed/{tag}_fail{attempt}')
        restart()
        env = f'{SIM_ENV} TRACE_RINGS=1 FILT=ma=8 RESID={CK}/iter{it:03d}.pt RESID_EXPLORE=1'
        dx(f'ulimit -c 0; export {env}; {PIX} {WS}/so101_infer.py --model-path {MODEL} --trials {TRIALS} --src {a} --dst {b} --jitter 5 --rel '
           f'--ensemble 0.0 --repeat 2 --trace {WS}/traces/rlc/{tag}', out=log, timeout=3600)
        print(f'  {tag}: {next((l.strip() for l in open(log, errors="ignore") if "RESULT" in l), "RESULT なし")}', flush=True)
    print(f'{tag} が 3 回とも終わらなかった。止める', flush=True); sys.exit(1)
print(f'開始 {time.strftime("%F %T")}  {NAME}  更新 {ITERS} × {TRIALS} 回  学ぶ側 {MOD}', flush=True)
if not exists(f'{CK}/iter000.pt'): dx(f'ulimit -c 0; {PIX} {WS}/{MOD} init {CK}', out=f'logs/rlc/{NAME}_init.log')
for it in range(ITERS):
    if exists(f'{CK}/iter{it + 1:03d}.pt'): continue
    a, b = CONDS[it % len(CONDS)]; tag = run(it, a, b)
    r = dx(f'ulimit -c 0; cd {WS}; {PIX} {WS}/{MOD} update {CK} {it} \'{WS}/traces/rlc/{tag}\' \'{WS}/logs/rlc/{tag}.log\' {WS}/{CSV}', out=f'logs/rlc/{tag}_update.log', timeout=1800)
    line = next((l.strip() for l in open(f'logs/rlc/{tag}_update.log', errors='ignore') if l.startswith('so101 update')), None)
    if not line: print(f'{tag}: 更新に失敗(logs/rlc/{tag}_update.log)。止める', flush=True); sys.exit(1)
    print(f'{time.strftime("%F %T")} {line}', flush=True)
    rows = list(csv.DictReader(open(CSV)))[-5:]
    if len(rows) == 5 and sum(int(x['trials_ok']) for x in rows) < 7:
        print(f'直近 5 更新の回の成功 {sum(int(x["trials_ok"]) for x in rows)}/{sum(int(x["trials"]) for x in rows)}。止める条件に当たった', flush=True); sys.exit(2)
print(f'全部終了 {time.strftime("%F %T")}', flush=True)
