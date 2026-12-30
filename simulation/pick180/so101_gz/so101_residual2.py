#!/usr/bin/env python3
"""強化学習の C の 2 版(rlc2、2026-12-06、PLAN.md「rlc2」、分析/2026-12-06_強化学習C_放したあとの補正.md の 6 節)。
方策・特徴・推論の中の動き(Runtime)は so101_residual.py のまま(so101_infer.py の RESID もそのまま使える)。変えたのは学ぶ側だけ:
  ① 報酬に「押し」の罰を足す: 放してから手の終わりまで、置いたコマの棒の中心からの距離が増えた分(0.1 秒ごとの増えの正の分の和、mm)× W_PUSH。
     中心へ寄る動きは罰にしない。rlc1 は「離れる前に押す」抜け道を学んだため(離れたあとの当たりだけを罰にしていた)
     (当たりを放した時から数える案は取らない: 3 群とも放してから約 1.7 秒は指が触れたまま(すき間 −1〜0 mm)で、押しと区別できないため)
  ② 離れたあとの当たりの罰は rlc1 と同じ
  ③ 手の終わりのずれは、報酬に足さず制約にする(PPO-Lagrangian): コスト c = 棒の中心からのずれ − REF[コマ](mm、符号つき)、
     制約 手ごとの c の平均 ≤ D。乗数 λ は更新ごとに λ ← clip(λ + ETA·(c の平均 − D), 0, LMAX)。
     コスト用の価値(vc、別の MLP)を持ち、優位 = 報酬の優位 − λ·コストの優位(Ray ら 2019 の PPO-Lagrangian と同じ形)
  ④ 揺らぎの始めを 0.3°(rlc1 は 0.5°。揺らぎだけで学びの中のずれが +2 mm ほど増えていたため)
  使い方(pixi の python、コンテナの中):
    python so101_residual2.py init <重みのフォルダ>
    python so101_residual2.py update <重みのフォルダ> <it> <trace の glob> <log の glob> <train csv>"""
import os, sys, math, glob, csv, re, json, time, numpy as np, torch, torch.nn as nn
HERE = '/workspace/pick180/so101_gz'; sys.path.insert(0, HERE)
import so101_residual as R1
from so101_residual import AC, mlp, NF, NA, REF, GAMMA, LAM, CLIP, EPOCHS, MB, LR, MV
STD0_2 = math.radians(0.3); W_PUSH = 4.0; D = 1.0; ETA = 1.0; LMAX = 20.0; LAM0 = 0.5; PUSH_CAP = 2.0; C_CAP = 7.0
def move_data(DC, tf, rzf, ok):
    """1 手の trace と決定の記録から、決定ごとの (特徴, 揺らぎ込みの値, log 確率, 報酬, コスト) と、数えた値を返す"""
    R = list(csv.DictReader(open(tf))); Z = list(csv.reader(open(rzf)))
    if not Z: return None
    mv = int(tf.rsplit('_move', 1)[1].split('.')[0]); a, b = os.path.basename(os.path.dirname(tf)).rsplit('_', 2)[-2:]
    piece, src, dst = DC.hanoi(DC.rname(a), DC.rname(b))[mv - 1]; rc = DC.rod_xy(dst); rad = DC.RAD[piece]
    g = np.array([float(r['gripper']) for r in R])
    Q = np.array([[float(r[k]) for k in DC.K.ARM] for r in R]); P = np.array([[float(r[f'{piece}_{c}']) for c in 'xyz'] for r in R])
    gd = np.degrees(g); opened = np.maximum.accumulate(gd > 60); hold = opened & (gd < 50); held = np.maximum.accumulate(hold); post = held & ~hold & (gd > 60)
    cost = np.zeros(len(R)); dmin = 1e9; sep = False; ev = np.zeros(len(R), bool)
    r_c = np.hypot(P[:, 0] - rc[0], P[:, 1] - rc[1]) * 1000   # 棒の中心からの距離 mm
    push = np.zeros(len(R)); last = None
    for i in range(0, len(R), 2):   # 0.1 秒ごと(dbg_contact.py と同じ)
        if not post[i]: continue
        if last is not None: push[i] = min(PUSH_CAP, max(0.0, r_c[i] - r_c[last]))   # コマが倒れて飛んだ手(NG、−10 は別に付く)で桁が外れないよう、0.1 秒あたり上限
        last = i
        L = DC.links(Q[i], g[i]); d = DC.min_clear(L, [(piece, P[i, :2], P[i, 2], P[i, 2] + DC.H, rad)], 'all')[piece][0]
        if sep: cost[i] = min(3.0, max(0.0, 1.0 - d)); ev[i] = True; dmin = min(dmin, d)
        elif d > 1.0: sep = True
    if not ok: push[:] = 0.0   # NG の手は −10 が付く。倒れて飛んだコマの動きで押しの罰の桁が外れないよう、押しは数えない
    ticks = [int(float(z[0])) for z in Z]; F = np.array([[float(v) for v in z[1:1 + NF]] for z in Z], np.float32)
    RAW = np.array([[float(v) for v in z[1 + NF:1 + NF + NA]] for z in Z], np.float32); LP = np.array([float(z[1 + NF + NA]) for z in Z], np.float32)
    rew = np.zeros(len(Z), np.float32); cst = np.zeros(len(Z), np.float32)
    for j, k in enumerate(ticks):
        k1 = ticks[j + 1] if j + 1 < len(ticks) else len(R); m = ev[k:k1]
        rew[j] = -(cost[k:k1][m].mean() if m.any() else 0.0) - W_PUSH * float(push[k:k1].sum())
    err = float(r_c[-1]); c_end = min(C_CAP, err) - REF[piece]   # 同じ理由で、ずれは判定の 7 mm で止める
    rew[-1] += -(0 if ok else 10.0); cst[-1] = c_end
    i0 = int(np.argmax(post)) if post.any() else 0
    return dict(F=F, RAW=RAW, LP=LP, R=rew, C=cst, piece=piece, err=err, c_end=c_end, dmin=dmin, contact=dmin <= 0, cost=float(cost.sum()),
                push=float(push.sum()), dr=float(r_c[-1] - r_c[i0]), ok=ok)
def init(d):
    os.makedirs(d, exist_ok=True); torch.manual_seed(0); ac = AC()
    with torch.no_grad(): ac.log_std.fill_(math.log(STD0_2))
    vc = mlp(1); opt = torch.optim.Adam(list(ac.parameters()) + list(vc.parameters()), lr=LR)
    p = f'{d}/iter000.pt'; assert not os.path.exists(p), f'{p} がもうある(上書きしない)'
    torch.save(dict(ac=ac.state_dict(), vc=vc.state_dict(), opt=opt.state_dict(), lam=LAM0, it=0), p); print('so101 init', p, 'σ', math.degrees(STD0_2), 'λ', LAM0)
def gae(r, v):
    n = len(v); adv = np.zeros(n, np.float32); last = 0.0
    for j in reversed(range(n)):
        nv = v[j + 1] if j + 1 < n else 0.0; delta = r[j] + GAMMA * nv - v[j]; last = delta + GAMMA * LAM * last; adv[j] = last
    return adv
def update(d, it, tglob, lglob, out_csv):
    DC = R1._dc(); ck = torch.load(f'{d}/iter{it:03d}.pt'); ac = AC(); ac.load_state_dict(ck['ac']); vc = mlp(1); vc.load_state_dict(ck['vc'])
    opt = torch.optim.Adam(list(ac.parameters()) + list(vc.parameters()), lr=LR); opt.load_state_dict(ck['opt']); lam = float(ck['lam'])
    oks, trials = {}, {}
    for lf in glob.glob(lglob):
        for l in open(lf, errors='ignore'):
            m = MV.search(l)
            if m: oks[(int(m[1]), int(m[2]))] = m[4] == 'OK'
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
    F, A, LP, ADV, RET, ADC, RETC = [], [], [], [], [], [], []
    with torch.no_grad():
        for e in eps:
            ft = torch.tensor(e['F']); v = ac.v(ft)[:, 0].numpy(); w = vc(ft)[:, 0].numpy()
            a = gae(e['R'], v); c = gae(e['C'], w)
            F.append(e['F']); A.append(e['RAW']); LP.append(e['LP']); ADV.append(a); RET.append(a + v); ADC.append(c); RETC.append(c + w)
    F, A, LP, ADV, RET, ADC, RETC = [torch.tensor(np.concatenate(x)) for x in (F, A, LP, ADV, RET, ADC, RETC)]
    ADVn = (ADV - ADV.mean()) / (ADV.std() + 1e-8); ADCn = (ADC - ADC.mean()) / (ADC.std() + 1e-8)
    # 優位 = 報酬 − λ·コスト(どちらも標準化してから合わせ、1 + λ で割って大きさをそろえる。Ray ら 2019 の PPO-Lagrangian の実装と同じ形)
    ADVt = (ADVn - lam * ADCn) / (1.0 + lam)
    N = len(F); kls = []; pls = []; vls = []
    for ep in range(EPOCHS):
        perm = torch.randperm(N)
        for i in range(0, N, MB):
            ix = perm[i:i + MB]; dist = ac.dist(F[ix]); lp = dist.log_prob(A[ix]).sum(1); ratio = (lp - LP[ix]).exp()
            pl = -torch.min(ratio * ADVt[ix], ratio.clamp(1 - CLIP, 1 + CLIP) * ADVt[ix]).mean()
            vl = ((ac.v(F[ix])[:, 0] - RET[ix]) ** 2).mean() + ((vc(F[ix])[:, 0] - RETC[ix]) ** 2).mean()
            opt.zero_grad(); (pl + 0.5 * vl).backward(); nn.utils.clip_grad_norm_(list(ac.parameters()) + list(vc.parameters()), 0.5); opt.step()
            with torch.no_grad(): kls.append(float((LP[ix] - lp).mean())); pls.append(float(pl)); vls.append(float(vl))
        if np.mean(kls[-max(1, N // MB):]) > 0.03: break
    jc = float(np.mean([e['c_end'] for e in eps])); lam_new = float(np.clip(lam + ETA * (jc - D), 0.0, LMAX))
    p = f'{d}/iter{it + 1:03d}.pt'; assert not os.path.exists(p), f'{p} がもうある(上書きしない)'
    torch.save(dict(ac=ac.state_dict(), vc=vc.state_dict(), opt=opt.state_dict(), lam=lam_new, it=it + 1), p)
    with torch.no_grad(): mu = float(np.degrees(ac.mean(F).abs().numpy()).mean())
    errs = {pc: [e['err'] for e in eps if e['piece'] == pc] for pc in REF}
    row = dict(it=it, trials=len(trials), trials_ok=sum(trials.values()), moves=len(eps), moves_ok=int(sum(e['ok'] for e in eps)), contact=int(sum(e['contact'] for e in eps)),
               cost_mean=round(float(np.mean([e['cost'] for e in eps])), 3), push_mean=round(float(np.mean([e['push'] for e in eps])), 3),
               dr_med=round(float(np.median([e['dr'] for e in eps])), 2), jc=round(jc, 3), lam=round(lam, 3), lam_new=round(lam_new, 3),
               ret_mean=round(float(np.mean([e['R'].sum() for e in eps])), 3),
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
