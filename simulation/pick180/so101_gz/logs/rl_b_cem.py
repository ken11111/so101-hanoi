#!/usr/bin/env python3
"""強化学習の B(2026-12-04、PLAN.md「強化学習の B」): 推論のときの値 3 つ(FILT ma、--ensemble、--repeat)を、報酬で CEM(交差エントロピー法)で探す。
WSL 側の python3(numpy なし)で、so101_gz から:  nohup python3 -u logs/rl_b_cem.py > logs/rl_b_cem.out 2>&1 &
- 1 候補 = 2 条件(-60→60、60→0)×[雑音なし 1 回 + 雑音 5 mm 2 回](始めのばらつき 5 mm)。実行ごとにシミュレーションを起こし直す(so101_eval.sh の RESTART_EACH と同じ)
- 雑音の seed は、同じ世代の候補で同じにする(比べる候補の雑音をそろえる)。世代ごとに変える
- 記録: logs/rlb/<候補>_<種類>_<元>_<先>.log、traces/rlb/<候補>_<種類>_<元>_<先>/、候補ごとの結果 logs/rl_b_cem.csv(追記)。
  すでに csv にある候補は飛ばす(途中から続けられる)。候補の値は世代ごとの乱数の seed で決まる
- 報酬(1 回ごとに足して、回数で割る): 成功した手 +1 − 0.5 ×(ずれ mm / 7)、失敗した手 −1、当たりの手 −1、関節の範囲を越えた手 −0.2、雑音なしの回の失敗 −3
"""
import csv, json, math, os, random, re, subprocess, sys, time
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); os.chdir(HERE)
C = 'pai_ros2_gpu'; WS = '/workspace/pick180/so101_gz'; MODEL = '~/checkpoints/train/hanoi_so101_g3e_en0_b64'
SIM_ENV = ('R_ROD=0.28 RING_SDF=_g3 GAP_S=0.006 PLACE_OFS=ring_l:1.8:-1.8,ring_m:1.0:0 HOME_Q=0,-1.72,1.65,0.6,0 VIA_UP=60 NO_IDLE=1 OPEN_WITH_PATH=1 '
           'PICK_SPEED=40 CARRY_SPEED=25 END_Z=0.180 END_STILL=0.3 GAP_XM=0.0025 GAP_L=0.004 LIFT_DT=0.4 CARRY_SEC=4.5 CHECK_MM=7 PICK_FIX=0 PLACE_HOLD=1.0 '
           'PLACE_CLEAR=20 CLEAR_YAW=1 IK_STOP=1e-9 CARRY_FIX_N=1 GRIP_WAIT=0.5 DESC_STEP=20')   # logs/pert_g3e.sh と同じ
PIX = 'source /opt/ros/humble/setup.bash; cd ~/pai_training && ~/.pixi/bin/pixi run --manifest-path ~/pai_training/pyproject.toml -e gpu python -u'
GENS, POP, ELITE = 5, 6, 2
CONDS = [(-60, 60), (60, 0)]
DIMS = [('ma', 1, 12, 6.0, 4.0, 1.0), ('ens', 0.0, 0.05, 0.02, 0.015, 0.004), ('rep', 1, 3, 2.0, 0.8, 0.3)]   # 名前、下限、上限、初めの平均、初めの標準偏差、標準偏差の下限
DEFAULT = dict(ma=1, ens=0.01, rep=2)
CSV = 'logs/rl_b_cem.csv'; FIELDS = ['gen', 'cand', 'name', 'ma', 'ens', 'rep', 'seed', 'trials', 'moves_ok', 'moves_ng', 'err_mean', 'contact', 'jl', 'nom_fail', 'reward', 'start', 'end']
os.makedirs('logs/rlb', exist_ok=True); os.makedirs('traces/rlb', exist_ok=True); os.makedirs('traces/rlb_failed', exist_ok=True)   # 止まった実行の traces はここへ移す(score の glob に入れない)
def sh(cmd, out=None, timeout=None):
    with (open(out, 'w') if out else open(os.devnull, 'w')) as f:
        return subprocess.run(['bash', '-c', cmd], stdout=f if out else subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=timeout)
def dx(c, **k): return sh(f'docker exec -u ubuntu {C} bash -lc "{c}"', **k)
def restart():
    dx('pkill -f [s]o101_pose_pub.py')
    for _ in range(3):
        r = sh('./sim_restart.sh')
        if 'READY' in (r.stdout or ''): break
    else: print('シミュレーションが 3 回とも起動しなかった。止める', flush=True); sys.exit(1)
    sh(f'docker exec -d -u ubuntu {C} bash -lc "source /opt/ros/humble/setup.bash; python3 {WS}/so101_pose_pub.py > /tmp/so101_pose_pub.log 2>&1"'); time.sleep(10)
def run(name, kind, a, b, trials, p, seed):
    tag = f'{name}_{kind}_{a}_{b}'; log = f'logs/rlb/{tag}.log'
    for attempt in (1, 2):
        if os.path.exists(log) and 'RESULT' in open(log, errors='ignore').read(): return log
        if os.path.exists(log): os.rename(log, f'{log}.fail{attempt}'); os.path.isdir(f'traces/rlb/{tag}') and os.rename(f'traces/rlb/{tag}', f'traces/rlb_failed/{tag}_fail{attempt}')
        restart()
        env = f'{SIM_ENV} TRACE_RINGS=1' + (f' FILT=ma={p["ma"]}' if p['ma'] > 1 else '') + (f' PERT=noise=5,seed={seed}' if kind.startswith('n5') else '')
        dx(f'ulimit -c 0; export {env}; {PIX} {WS}/so101_infer.py --model-path {MODEL} --trials {trials} --src {a} --dst {b} --jitter 5 --rel '
           f'--ensemble {p["ens"]} --repeat {p["rep"]} --trace {WS}/traces/rlb/{tag}', out=log, timeout=3600)
        print(f'  {tag}: {next((l.strip() for l in open(log, errors="ignore") if "RESULT" in l), "RESULT なし")}', flush=True)
    return log
MV = re.compile(r'(\d+)回目 (\d+)手目 \S+: .* (OK|NG).*置いたコマの棒からのずれ ([\d.]+) mm')
def evaluate(gen, cand, p, seed):
    name = f'rlb_g{gen}c{cand}'; t0 = time.strftime('%F %T'); logs = []
    for a, b in CONDS:
        logs.append(('nom', run(name, 'nom', a, b, 1, p, seed), a, b))
        logs.append(('n5', run(name, 'n5', a, b, 2, p, seed + (0 if (a, b) == CONDS[0] else 100)), a, b))
    dx(f'cd {WS}; nice -n 19 python3 logs/rl_b_score.py {name}')
    sc = json.load(open(f'logs/rlb/{name}_score.json'))
    trials = ok = ng = contact = jl = nom_fail = 0; R = 0.0; errs = []
    for kind, log, a, b in logs:
        seen = set()
        for l in open(log, errors='ignore'):
            m = MV.search(l)
            if not m: continue
            tr, mv, res, e = int(m[1]), int(m[2]), m[3], float(m[4]); seen.add(tr)
            if res == 'OK': ok += 1; errs.append(e); R += 1 - 0.5 * e / 7
            else: ng += 1; R -= 1; nom_fail += kind == 'nom'; R -= 3 * (kind == 'nom')
        trials += 1 if kind == 'nom' else 2
    for f, v in sc.items(): contact += v.get('contact', 0); jl += v.get('jl', 0)
    R += -1 * contact - 0.2 * jl
    row = dict(gen=gen, cand=cand, name=name, ma=p['ma'], ens=p['ens'], rep=p['rep'], seed=seed, trials=trials, moves_ok=ok, moves_ng=ng,
               err_mean=round(sum(errs) / len(errs), 2) if errs else '', contact=contact, jl=jl, nom_fail=nom_fail, reward=round(R / trials, 3), start=t0, end=time.strftime('%F %T'))
    new = not os.path.exists(CSV)
    with open(CSV, 'a', newline='') as f:
        w = csv.DictWriter(f, FIELDS); new and w.writeheader(); w.writerow(row)
    print(f'so101 g{gen}c{cand} {p} 報酬 {row["reward"]}  手 OK {ok} NG {ng}  ずれ平均 {row["err_mean"]}  当たり {contact}  範囲越え {jl}  雑音なしの失敗 {nom_fail}', flush=True)
    return row
def sample(rng, mean, sd):
    p = {}
    for (k, lo, hi, *_), mu, s in zip(DIMS, mean, sd):
        v = min(hi, max(lo, rng.gauss(mu, s))); p[k] = int(round(v)) if k in ('ma', 'rep') else round(v, 4)
    return p
done = {(int(r['gen']), int(r['cand'])): r for r in csv.DictReader(open(CSV))} if os.path.exists(CSV) else {}
mean = [d[3] for d in DIMS]; sd = [d[4] for d in DIMS]
print(f'開始 {time.strftime("%F %T")}  世代 {GENS} × 候補 {POP}、上位 {ELITE}', flush=True)
for gen in range(1, GENS + 1):
    rng = random.Random(1000 + gen); seed = 10 * gen
    cands = [sample(rng, mean, sd) for _ in range(POP)]
    if gen == 1: cands[0] = dict(DEFAULT)
    print(f'== 世代 {gen} 平均 {[round(m, 3) for m in mean]} 標準偏差 {[round(s, 3) for s in sd]} {time.strftime("%F %T")}', flush=True)
    rows = []
    for c, p in enumerate(cands):
        rows.append(done[(gen, c)] if (gen, c) in done else evaluate(gen, c, p, seed))
    el = sorted(rows, key=lambda r: -float(r['reward']))[:ELITE]
    for i, (k, lo, hi, _, _, floor) in enumerate(DIMS):
        v = [float(r[k]) for r in el]; mu = sum(v) / len(v); s = math.sqrt(sum((x - mu) ** 2 for x in v) / len(v))
        mean[i] = mu; sd[i] = 0.5 * sd[i] + 0.5 * max(s, floor)
    print(f'   上位: {[(r["name"], r["ma"], r["ens"], r["rep"], r["reward"]) for r in el]}', flush=True)
allr = list(csv.DictReader(open(CSV))); best = max(allr, key=lambda r: float(r['reward']))
fin = dict(ma=int(round(mean[0])), ens=round(mean[1], 4), rep=int(round(mean[2])))
json.dump(dict(best_single=best, final_mean=fin), open('logs/rl_b_best.json', 'w'), indent=1, ensure_ascii=False)
print(f'全部終了 {time.strftime("%F %T")}  一番報酬の高い候補 {best["name"]}({best["ma"]}, {best["ens"]}, {best["rep"]}、{best["reward"]})  最後の分布の平均 {fin}', flush=True)
