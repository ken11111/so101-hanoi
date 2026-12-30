#!/usr/bin/env python3
"""強化学習の C(2026-12-05、PLAN.md「強化学習の C」案 1): g3e の指令に足す補正 Δ(腕の 5 関節、各 ±2°)を PPO で学ぶ。
補正を効かせるのは、放してから(ハンドが 60° を越えてから)手の終わりまで。0.2 秒(4 周期)ごとに Δ を決めて、次まで同じ値を足す。
  so101_infer.py が RESID=<重み> のときに Runtime を使う(RESID_EXPLORE=1 で揺らぎあり、0 で平均だけ)。決めた所は <trace>/rz/trial*_move*.csv に書く
  学ぶ側(pixi の python、コンテナの中):
    python so101_residual.py init <重みのフォルダ>                     → iter000.pt(最後の層 0 = 学ぶ前は g3e と同じ動き)
    python so101_residual.py update <重みのフォルダ> <it> <trace の glob> <log の glob>   → iter<it+1>.pt、logs/rlc/<名前>_train.csv に 1 行
報酬(1 回の決定ごと): 指・腕と置いたコマのすき間 d[mm] が 1 未満のとき −(1 − d)(0.1 秒ごとの平均、d は −2 で止める。指が一度 1 mm 離れてから数える。logs/dbg_contact.py と同じ)
  手の終わりに −0.5 ×(棒の中心からのずれ − 学ぶ前の中央)の正の分、その手が NG なら −10"""
import os, sys, math, glob, csv, re, json, time, numpy as np, torch, torch.nn as nn
HERE = '/workspace/pick180/so101_gz'; sys.path.insert(0, HERE)
NF, NA, HOLD = 16, 5, 4
DMAX = math.radians(2.0); STD0 = math.radians(0.5)
REF = {'ring_s': 0.41, 'ring_m': 1.11, 'ring_l': 1.61}   # 学ぶ前(B の値、雑音なし 98 手)の手の終わりの、棒の中心からのずれの中央 mm(logs/dbg_post_release.py)
GAMMA, LAM, CLIP, EPOCHS, MB, LR = 0.99, 0.95, 0.2, 10, 64, 3e-4
def features(rel_local, t_rel, q5, a5, g, radius):
    return np.concatenate([np.asarray(rel_local) / 0.05, [t_rel / 5.0], q5, (np.asarray(a5) - np.asarray(q5)) * 5.0, [g / 1.5], [radius / 0.02]]).astype(np.float32)
def mlp(o, last_zero=False):
    m = nn.Sequential(nn.Linear(NF, 64), nn.Tanh(), nn.Linear(64, 64), nn.Tanh(), nn.Linear(64, o))
    if last_zero: nn.init.zeros_(m[-1].weight); nn.init.zeros_(m[-1].bias)
    return m
class AC(nn.Module):
    def __init__(s):
        super().__init__(); s.pi = mlp(NA, True); s.v = mlp(1); s.log_std = nn.Parameter(torch.full((NA,), math.log(STD0)))
    def mean(s, f): return DMAX * torch.tanh(s.pi(f))
    def dist(s, f): return torch.distributions.Normal(s.mean(f), s.log_std.exp())
class Runtime:
    """推論の中で使う(CPU)。act(f) → (足す Δ[rad] 5 個、揺らぎ込みの値、log 確率)"""
    def __init__(s, path, explore):
        s.ac = AC(); s.ac.load_state_dict(torch.load(path, map_location='cpu')['ac']); s.ac.eval(); s.explore = explore
        s.rng = torch.Generator().manual_seed(int(time.time() * 1000) % 2**31)
    def act(s, f):
        with torch.no_grad():
            ft = torch.tensor(f)[None]; d = s.ac.dist(ft)
            raw = (d.mean + d.stddev * torch.randn(d.mean.shape, generator=s.rng)) if s.explore else d.mean
            return np.clip(raw[0].numpy(), -DMAX, DMAX), raw[0].numpy(), float(d.log_prob(raw).sum())
def _dc():
    """logs/dbg_contact.py の関数を使う(読み込むと本体が走るので、出力を /dev/null、群なしにして読む)"""
    argv = sys.argv; sys.argv = ['dbg_contact', '/dev/null']; sys.path.insert(0, f'{HERE}/logs')
    import dbg_contact as DC
    sys.argv = argv; return DC
MV = re.compile(r'(\d+)回目 (\d+)手目 (ring_\w): .* (OK|NG).*置いたコマの棒からのずれ ([\d.]+) mm')
def move_data(DC, tf, rzf, ok):
    """1 手の trace と決定の記録から、決定ごとの (特徴, 揺らぎ込みの値, log 確率, 報酬) と、数えた値を返す"""
    R = list(csv.DictReader(open(tf))); Z = list(csv.reader(open(rzf)))
    if not Z: return None
    mv = int(tf.rsplit('_move', 1)[1].split('.')[0]); a, b = os.path.basename(os.path.dirname(tf)).rsplit('_', 2)[-2:]
    piece, src, dst = DC.hanoi(DC.rname(a), DC.rname(b))[mv - 1]; rc = DC.rod_xy(dst); rad = DC.RAD[piece]
    t = np.array([float(r['t']) for r in R]); g = np.array([float(r['gripper']) for r in R])
    Q = np.array([[float(r[k]) for k in DC.K.ARM] for r in R]); P = np.array([[float(r[f'{piece}_{c}']) for c in 'xyz'] for r in R])
    gd = np.degrees(g); opened = np.maximum.accumulate(gd > 60); hold = opened & (gd < 50); held = np.maximum.accumulate(hold); post = held & ~hold & (gd > 60)
    cost = np.zeros(len(R)); dmin = 1e9; sep = False; ev = np.zeros(len(R), bool)
    for i in range(0, len(R), 2):   # 0.1 秒ごと(dbg_contact.py と同じ)
        if not post[i]: continue
        L = DC.links(Q[i], g[i]); d = DC.min_clear(L, [(piece, P[i, :2], P[i, 2], P[i, 2] + DC.H, rad)], 'all')[piece][0]
        if sep: cost[i] = min(3.0, max(0.0, 1.0 - d)); ev[i] = True; dmin = min(dmin, d)
        elif d > 1.0: sep = True
    ticks = [int(float(z[0])) for z in Z]; F = np.array([[float(v) for v in z[1:1 + NF]] for z in Z], np.float32)
    RAW = np.array([[float(v) for v in z[1 + NF:1 + NF + NA]] for z in Z], np.float32); LP = np.array([float(z[1 + NF + NA]) for z in Z], np.float32)
    rew = np.zeros(len(Z), np.float32)
    for j, k in enumerate(ticks):
        k1 = ticks[j + 1] if j + 1 < len(ticks) else len(R); m = ev[k:k1]
        rew[j] = -(cost[k:k1][m].mean() if m.any() else 0.0)
    err = float(np.hypot(*(P[-1, :2] - rc)) * 1000)
    rew[-1] += -0.5 * max(0.0, err - REF[piece]) - (0 if ok else 10.0)
    return dict(F=F, RAW=RAW, LP=LP, R=rew, piece=piece, err=err, dmin=dmin, contact=dmin <= 0, cost=float(cost.sum()), ok=ok,
                mu=float(np.degrees(np.abs(RAW)).mean()))
def init(d):
    os.makedirs(d, exist_ok=True); torch.manual_seed(0); ac = AC(); opt = torch.optim.Adam(ac.parameters(), lr=LR)
    p = f'{d}/iter000.pt'; assert not os.path.exists(p), f'{p} がもうある(上書きしない)'
    torch.save(dict(ac=ac.state_dict(), opt=opt.state_dict(), it=0), p); print('so101 init', p)
def update(d, it, tglob, lglob, out_csv):
    DC = _dc(); ck = torch.load(f'{d}/iter{it:03d}.pt'); ac = AC(); ac.load_state_dict(ck['ac']); opt = torch.optim.Adam(ac.parameters(), lr=LR); opt.load_state_dict(ck['opt'])
    oks = {}
    for lf in glob.glob(lglob):
        for l in open(lf, errors='ignore'):
            m = MV.search(l)
            if m: oks[(int(m[1]), int(m[2]))] = m[4] == 'OK'
    trials = {}
    for lf in glob.glob(lglob):
        for l in open(lf, errors='ignore'):
            m = re.match(r'^(\d+)回目: (成功|失敗)', l)
            if m: trials[int(m[1])] = m[2] == '成功'
    eps = []
    for td in sorted(x for x in glob.glob(tglob) if os.path.isdir(x)):
        for tf in sorted(glob.glob(f'{glob.escape(td)}/trial*_move*.csv')):
            tr, mv = [int(v) for v in re.findall(r'trial(\d+)_move(\d+)', tf)[0]]; rzf = f'{td}/rz/trial{tr}_move{mv}.csv'
            if not os.path.exists(rzf) or (tr, mv) not in oks: continue
            e = move_data(DC, tf, rzf, oks[(tr, mv)])
            if e: eps.append(e)
    assert eps, 'この回の決定の記録が無い'
    # GAE(手ごとに 1 つの話。手の終わりで切る)
    F, A, LP, ADV, RET = [], [], [], [], []
    with torch.no_grad():
        for e in eps:
            v = ac.v(torch.tensor(e['F']))[:, 0].numpy(); n = len(v); adv = np.zeros(n, np.float32); last = 0.0
            for j in reversed(range(n)):
                nv = v[j + 1] if j + 1 < n else 0.0; delta = e['R'][j] + GAMMA * nv - v[j]; last = delta + GAMMA * LAM * last; adv[j] = last
            F.append(e['F']); A.append(e['RAW']); LP.append(e['LP']); ADV.append(adv); RET.append(adv + v)
    F, A, LP, ADV, RET = [torch.tensor(np.concatenate(x)) for x in (F, A, LP, ADV, RET)]
    ADVn = (ADV - ADV.mean()) / (ADV.std() + 1e-8); N = len(F); kls = []; pls = []; vls = []
    for ep in range(EPOCHS):
        perm = torch.randperm(N)
        for i in range(0, N, MB):
            ix = perm[i:i + MB]; dist = ac.dist(F[ix]); lp = dist.log_prob(A[ix]).sum(1); ratio = (lp - LP[ix]).exp()
            pl = -torch.min(ratio * ADVn[ix], ratio.clamp(1 - CLIP, 1 + CLIP) * ADVn[ix]).mean(); vl = ((ac.v(F[ix])[:, 0] - RET[ix]) ** 2).mean()
            opt.zero_grad(); (pl + 0.5 * vl).backward(); nn.utils.clip_grad_norm_(ac.parameters(), 0.5); opt.step()
            with torch.no_grad(): kls.append(float((LP[ix] - lp).mean())); pls.append(float(pl)); vls.append(float(vl))
        if np.mean(kls[-max(1, N // MB):]) > 0.03: break   # 方策が動きすぎたら、この回の更新はここまで
    p = f'{d}/iter{it + 1:03d}.pt'; assert not os.path.exists(p), f'{p} がもうある(上書きしない)'
    torch.save(dict(ac=ac.state_dict(), opt=opt.state_dict(), it=it + 1), p)
    with torch.no_grad(): mu = float(np.degrees(ac.mean(F).abs().numpy()).mean())
    errs = {pc: [e['err'] for e in eps if e['piece'] == pc] for pc in REF}
    row = dict(it=it, trials=len(trials), trials_ok=sum(trials.values()), moves=len(eps), moves_ok=int(sum(e['ok'] for e in eps)), contact=int(sum(e['contact'] for e in eps)),
               cost_mean=round(float(np.mean([e['cost'] for e in eps])), 3), ret_mean=round(float(np.mean([e['R'].sum() for e in eps])), 3),
               dmin_med=round(float(np.median([e['dmin'] for e in eps if e['dmin'] < 1e8] or [np.nan])), 2),
               **{f'err_{pc[5]}': round(float(np.median(v)), 2) if v else '' for pc, v in errs.items()},
               std_deg=round(float(np.degrees(ac.log_std.exp().detach().numpy()).mean()), 3), mean_abs_deg=round(mu, 3),
               kl=round(float(np.mean(kls)), 4), pl=round(float(np.mean(pls)), 4), vl=round(float(np.mean(vls)), 4), epochs=ep + 1, n=N, time=time.strftime('%F %T'))
    new = not os.path.exists(out_csv)
    with open(out_csv, 'a', newline='') as f:
        w = csv.DictWriter(f, list(row)); new and w.writeheader(); w.writerow(row)
    print('so101 update', json.dumps(row, ensure_ascii=False, default=float), flush=True)
if __name__ == '__main__':
    if sys.argv[1] == 'init': init(sys.argv[2])
    elif sys.argv[1] == 'update': update(sys.argv[2], int(sys.argv[3]), sys.argv[4], sys.argv[5], sys.argv[6])
