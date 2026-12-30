#!/usr/bin/env python3
"""[so101_gz 用] 学習したモデル(ACT)で、棒に刺すハノイの塔(3個、7手、台座付きの棒)を解く。hanoi_rod/rhanoi_infer.py と同じ考え方(そのファイルは変えない)。
  使い方(コンテナの中、pixi の環境で。シミュレーションと so101_pose_pub.py の起動中に):
    python so101_infer.py --model-path <モデル> [--trials 2] [--src -60] [--dst 60] [--jitter 0] [--trace <フォルダ>]
- どのコマをどこへ運ぶか(7手の順番)は、ハノイの塔の解き方(solve)が決める。1手ぶんの腕とハンドの動きは、すべてモデルが出す
  (入力: 関節の角度 6個、運ぶコマの今の位置、置く目標の位置、その手を始めてからの時間、コマの半径。出力を 20Hz でそのまま送る)
- 1手の終わり: ハンドが開いていて、ハンドが運ぶ高さにあり、置く先の棒の向きにある状態が 0.5 秒続いた(10 秒より後)
- 1手ごとに、3個すべてが、あるべき棒の、あるべき段にあるかを確かめる(棒の中心から 7 mm 未満、高さのずれ 4 mm 未満、傾き 3°未満)。外れたら、その回は打ち切る
- 時間はシミュレーションの時刻(関節の角度の時刻)で数える
"""
import argparse, math, os, random, sys, time
sys.path.insert(0, '/workspace/pick180/so101_gz')
import numpy as np, rclpy, torch
from geometry_msgs.msg import PointStamped
from lerobot.common.policies.act.modeling_act import ACTPolicy, ACTTemporalEnsembler
import so101_lib as L, so101_kin as K
NAMES = list(L.RINGS); ROD = {-60: 'rod_m60', 0: 'rod_0', 60: 'rod_p60'}
# 2026-11-29: ずれを入れた評価(CRANE+ の hanoi_rod/pert_infer.py と同じ項目。そのファイルは変えない)。環境変数 PERT にカンマ区切りで書く。空なら今までと同じ動き
#   noise=<mm> 運ぶコマの位置(x, y, z)に正規分布の雑音(標準偏差)を毎周期足す / delay=<秒> 運ぶコマの位置をその秒数だけ前の値にする(0.05 秒単位)
#   freeze=1 運ぶコマの位置をその手の始めの値のまま / tscale=<倍> モデルへ入れる時間をこの倍に / lag=<秒> 指令を 1次遅れ(時定数)に通して送る
#   off_j1〜off_j5=<度> 関節の原点のずれ(本当の角度 = 思っている角度 + ずれ。送る指令にずれを足し、モデルへ入れる角度からずれを引く。j1 = 土台、j2 = 肩) / seed=<整数>
#   est=1 (2026-12-07 実機の案 C)運ぶコマの位置を測らずに推定してモデルへ入れる。つかむ前 = 元の棒の中心(高さは段から)。つかんで(ハンドが 60° を越えたあと 50° 未満)
#         閉じ終わった(1 周期の動きが 0.2° 未満)あと = 腕の角度からの手(gripper_link)の位置 + 大きさごとの決まったずれ EST_REL。放した(また 60° を越えた)あと = 置く先の棒の中心(高さは段から)。
#         noise・delay・FILT はこの推定の値に掛かる。判定と TRACE_RINGS は本当の位置のまま
#   droop=<K> (2026-12-07 Adv2 の 2)サーボのたれ。実機のサーボは中の P 制御で位置を合わせるので、重さを支えるトルク τ_g だけ指令より下がる(実際 = 指令 − τ_g / K)。
#         K[Nm/rad] は 1 関節の位置の剛性(全関節同じ)。毎周期 so101_grav.tau_g(今の角度、ハンド、持ったコマ)/ K を送る指令から引く。手の中(ハンドが 60° を越えたあと 50° 未満、また 60° を越えるまで)はコマの重さも足す。
#         手の間の go_home などの台本の動きには入れない
#   gchk=<度> (2026-12-08 案 C の続き)est=1 のとき、つかめたかの確かめ。持った(60° を越えたあと 50° 未満)あと、放す前にハンドが <度> 未満まで閉じたら、空の手と見なす。
#         推定を手の始めの値(元の棒の中心と段)に戻し、開く → 閉じるの見分けを始めからやり直す。回数を「空の手」として表示する。コマを持つと 小 5.5°・中 11°・大 11〜25°、空は −10°
#   gretry=<回> (2026-12-08 gchk の続き)gchk で空の手を見つけたら、その手のモデルを止め、台本で ハンドを開く → 手(gripper_link)を 40 mm 真上へ → 元の棒の上(Z_CARRY)→ 手の始めの姿勢
#         (1 手目はたたんだ姿勢、ほかは前の手の終わりの姿勢)へ戻し、同じ手をモデルで始めから(policy.reset、時刻 0)やり直す。1 手につき <回> まで。やり直す前の記録は trial<回>_move<手>.csv.empty<n> に名前を変えて残す
#   gcomp=<K^> (2026-12-08 Adv2 の 2 の続き)重力補償。毎周期 τ_g(今の角度、ハンド、持ったコマ)/ K^ を送る指令に足す。droop=<K> と一緒に使うと、残るたれは τ_g (1/K − 1/K^)
#   pause=<秒> (2026-12-11 カメラ検出の検討)持ち上げの途中(持った(60° を越えたあと 50° 未満)ときから手が 50 mm 上がった所)で、1 手に 1 回、腕をその場の角度で止める。ハンドの指令は握ったまま。
#         その間、モデルは呼ばず、手の時計(時間の入力)も進めない。止めている間の角度とコマの位置は <trace>.pause.csv に残す
#   pat=<lift|close|open> (2026-12-11)pause で止める所。lift(既定)= 上の、持ち上げの途中。close = 閉じる指令が始まった(85° を切った)とき。ハンドは開いたまま止める。open = 放す指令が始まった(握る指令 −5° 未満のあと 3° を越えた)とき。ハンドは、それまでの握る指令の最小のまま止める
PERT = dict(kv.split('=') for kv in os.environ.get('PERT', '').split(',') if kv)
assert set(PERT) <= {'noise', 'delay', 'freeze', 'tscale', 'lag', 'off_j1', 'off_j2', 'off_j3', 'off_j4', 'off_j5', 'seed', 'est', 'droop', 'gchk', 'gcomp', 'gretry', 'pause', 'pat'}, f'PERT に知らない項目: {PERT}'
P_NOISE = float(PERT.get('noise', 0)) / 1000; P_FREEZE = PERT.get('freeze') == '1'; P_TS = float(PERT.get('tscale', 1)); P_LAG = float(PERT.get('lag', 0))
P_EST = PERT.get('est') == '1'
P_DROOP = float(PERT.get('droop', 0)); P_GCOMP = float(PERT.get('gcomp', 0)); P_GCHK = float(PERT['gchk']) if 'gchk' in PERT else None
P_PAUSE = float(PERT.get('pause', 0)); P_PAT = PERT.get('pat', 'lift'); assert P_PAT in ('lift', 'close', 'open'); P_GRETRY = int(PERT.get('gretry', 0)); assert not P_GRETRY or P_GCHK is not None, 'gretry は gchk と一緒に使う'
if P_DROOP or P_GCOMP: import so101_grav as SGV
RING_KG = {'ring_l': 0.055, 'ring_m': 0.032, 'ring_s': 0.015}   # シミュレーションのコマの質量
# 手から見たコマの位置[m](gripper_link の座標)。B の確かめ prlbn0 の 98 手で、閉じ終わって 0.5 秒後から放す 0.5 秒前までの中央値の平均(分析/est_c_offline.py、2026-12-07)。実機では 1 回測って決める値
EST_REL = {'ring_l': (0.0091, 0.0267, -0.0768), 'ring_m': (0.0051, 0.0263, -0.0771), 'ring_s': (0.0011, 0.0227, -0.0591)}
P_OFF = np.radians([float(PERT.get(f'off_j{i}', 0)) for i in range(1, 6)] + [0.0]); P_RNG = np.random.default_rng(int(PERT.get('seed', 0)))
if PERT: print('ずれの設定 PERT =', os.environ['PERT'], flush=True)
# 2026-11-30: 雑音への対策(推論の側だけ。学習し直さない)。環境変数 FILT。空なら今までと同じ
#   ma=<N> 運ぶコマの位置(雑音・遅れを入れたあとの値)を、その手の中の直近 N 周期(0.05 秒ずつ)で平均してからモデルへ入れる
FILT = dict(kv.split('=') for kv in os.environ.get('FILT', '').split(',') if kv)
assert set(FILT) <= {'ma'}, f'FILT に知らない項目: {FILT}'
F_MA = int(FILT.get('ma', 0))
if FILT: print('位置のフィルタ FILT =', os.environ['FILT'], flush=True)
def solve(n, a, b, c): return [] if n == 0 else solve(n - 1, a, c, b) + [(a, b)] + solve(n - 1, c, b, a)
def polar(x, y): return [math.atan2(y - L.PAN_XY[1], x - L.PAN_XY[0]), math.hypot(x - L.PAN_XY[0], y - L.PAN_XY[1])]
END_Z = float(os.environ.get('END_Z', 0))   # >0: 手の終わりと数える gripper_link の高さ[m](0 は今までと同じ Z_CARRY − 0.03)。2026-12-02 g3e: 上げきった所(見本の終わり)にそろえる
END_STILL = float(os.environ.get('END_STILL', 0))   # >0: 加えて、腕の関節の 1 tick(0.05 秒)の動きがこの角度[度]より小さいこと(止まっていること)
TRACE_RINGS = os.environ.get('TRACE_RINGS') == '1'   # 2026-12-04 強化学習の B: trace の末に 3 つのコマの本当の位置(x, y, z、雑音を入れる前)を足す。空なら今までと同じ列
RESID = os.environ.get('RESID', '')   # 2026-12-05 強化学習の C: 補正の方策の重み(so101_residual.py)。放してから手の終わりまで、指令に Δ を足す。空なら今までと同じ動き
RESID_EXPLORE = os.environ.get('RESID_EXPLORE', '1') == '1'   # 1: 揺らぎあり(学ぶとき)、0: 平均だけ(確かめるとき)
RESID_FIXED = os.environ.get('RESID_FIXED', '')   # 2026-12-07: 決まった補正の表(csv、1 行 = 放してからの決定 k(0.2 秒ごと)、列 = 関節 5 つの Δ[rad])。状態を見ずに、RESID と同じ時刻から k 行目を足す(表の終わりからは最後の行)。RESID と同時には使わない。空なら今までと同じ
HOME_CHECK = os.environ.get('HOME_CHECK') == '1'   # 2026-12-07: 1 のとき、7 手を終えた回のあとに go_home をして、その間の関節とコマ 3 つの位置を <trace>/trial<回>_home.csv に残し、前後のコマの動き・傾きと判定を出す。空なら今までと同じ
if RESID and RESID_FIXED: print('RESID と RESID_FIXED は同時に使わない', flush=True); sys.exit(2)
if RESID:
    import so101_residual as RZ; print('補正の方策 RESID =', RESID, '揺らぎ', RESID_EXPLORE, flush=True)
if RESID_FIXED:
    import so101_residual as RZ; RZF = np.atleast_2d(np.loadtxt(RESID_FIXED, delimiter=',')); print('決まった補正 RESID_FIXED =', RESID_FIXED, len(RZF), '行', flush=True)
class Runner(L.Arm):
    def __init__(s, a):
        super().__init__()
        s.policy = ACTPolicy.from_pretrained(a.model_path); s.policy.config.n_action_steps = 1
        if a.ensemble is not None:
            s.policy.config.temporal_ensemble_coeff = a.ensemble; s.policy.temporal_ensembler = ACTTemporalEnsembler(a.ensemble, s.policy.config.chunk_size)
        s.policy.eval(); s.dev = torch.device('cuda' if torch.cuda.is_available() else 'cpu'); s.policy.to(s.dev)
        s.repeat, s.timeout, s.rel = a.repeat, a.timeout, a.rel; s.pos = {}; s.est_pre = None; s.gchk_n = 0; s.can_retry = False; s.retry_n = 0   # est_pre: est=1 のとき、つかむ前の推定の位置(main が手ごとに入れる)
        s.rz = RZ.Runtime(RESID, RESID_EXPLORE) if RESID else None; s.rz_path = None
        for n in NAMES: s.create_subscription(PointStamped, f'/hanoi/{n}', lambda m, n=n: s.pos.__setitem__(n, (m.point.x, m.point.y, m.point.z)), 10)
    def run_move(s, piece, goal, trace=None):
        s.rz_rows = []; sec = s._run_move(piece, goal, trace)
        if s.rz and s.rz_path:
            with open(s.rz_path, 'w') as f: f.writelines(','.join(f'{v:.6g}' for v in r) + '\n' for r in s.rz_rows)
        return sec
    def _run_move(s, piece, goal, trace=None):
        rz_open = rz_held = False; rz_t0 = None; rz_d = np.zeros(5)
        s.policy.reset(); t0 = s.now(); tick = 0; action = None; top = 0; q_prev = None; hist = []; obs = []; cmd = None; dl = int(round(float(PERT.get('delay', 0)) / s.DT))
        p_open = p_done = False; p_z0 = None; p_min = 1e9
        e_open = e_held = e_in = e_done = False; e_gp = None; e_cur = s.est_pre; d_open = d_held = d_done = False
        th0, r0 = polar(*(e_cur if P_EST else s.pos[piece])[:2]); a0 = math.radians(round(math.degrees(th0) / 60) * 60); so = [r0 - L.R_ROD, r0 * (th0 - a0)]   # 手の始めのずれ(--rel のとき)
        if trace: trace.write('t,' + ','.join(K.ARM) + ',gripper,piece_th,piece_r,piece_z,goal_th,goal_r,goal_z,' + ','.join('a_' + j for j in K.ARM) + ',a_gripper' + (''.join(f',{n}_x,{n}_y,{n}_z' for n in NAMES) if TRACE_RINGS else '') + '\n')
        while tick * s.DT < s.timeout:
            w0 = time.time()
            while s.now() < t0 + tick * s.DT:
                time.sleep(0.002)
                if time.time() - w0 > 30: print('シミュレーションの時刻が 30 秒進まない(シミュレーションが止まっている)', flush=True); sys.exit(4)
            if P_PAUSE and P_PAT == 'lift' and not p_done and cmd is not None:   # 上の PERT の説明(pause)
                gd = math.degrees(s.js['gripper']); p_open |= gd > 60; hz = K.fk(s.q())[2, 3]
                if p_open and gd < 50 and p_z0 is None: p_z0 = hz
                if p_z0 is not None and hz > p_z0 + 0.05:
                    p_done = True; s.cmd_q = s.q(); n_ = int(round(P_PAUSE / s.DT)); p0 = s.now(); rows_ = []
                    for i_ in range(n_):
                        while s.now() < p0 + i_ * s.DT:
                            time.sleep(0.002)
                            if time.time() - w0 > 60: print('止めている間に、シミュレーションの時刻が進まない', flush=True); sys.exit(4)
                        s._send(); rows_.append([s.now() - p0, *s.q(), s.js['gripper'], *s.pos[piece]])
                    while s.now() < p0 + P_PAUSE: time.sleep(0.002)
                    t0 += s.now() - p0; print(f'  止めた: {tick * s.DT:.2f} 秒目、{P_PAUSE:.1f} 秒間', flush=True)
                    if trace:
                        with open(trace.name + '.pause.csv', 'w') as f_: f_.write('t,' + ','.join(K.ARM) + ',gripper,x,y,z\n'); f_.writelines(','.join(f'{v:.5f}' for v in r_) + '\n' for r_ in rows_)
            state = (np.array([s.js[j] for j in K.ARM] + [s.js['gripper']]) - P_OFF).astype(np.float32)
            if P_EST:   # 案 C: 測らずに推定する(上の PERT の説明)
                gd = math.degrees(s.js['gripper']); e_open |= gd > 60; e_held |= e_open and gd < 50
                if e_held and not e_in and e_gp is not None and abs(gd - e_gp) < 0.2: e_in = True   # 閉じ終わった
                if P_GCHK is not None and e_held and not e_done and gd < P_GCHK:   # 空の手(gchk)。推定を元に戻して、開く → 閉じるの見分けをやり直す
                    s.gchk_n += 1
                    if s.can_retry: print(f'  空の手(ハンド {gd:.1f}° < {P_GCHK}°、{tick * s.DT:.1f} 秒)。モデルを止めて台本で戻し、やり直す', flush=True); return 'EMPTY'
                    e_open = e_held = e_in = False; e_cur = s.est_pre; print(f'  空の手(ハンド {gd:.1f}° < {P_GCHK}°、{tick * s.DT:.1f} 秒)。推定を元の棒に戻す', flush=True)
                if e_held and gd > 60 and not e_done: e_done = True; e_cur = (L.PAN_XY[0] + goal[1] * math.cos(goal[0]), L.PAN_XY[1] + goal[1] * math.sin(goal[0]), goal[2])
                if e_in and not e_done: T = K.fk(s.q()); e_cur = tuple(T[:3, :3] @ np.array(EST_REL[piece]) + T[:3, 3])
                e_gp = gd
            hist.append(e_cur if P_EST else s.pos[piece]); x, y, z = hist[0] if P_FREEZE else hist[max(0, len(hist) - 1 - dl)]
            if P_NOISE: x, y, z = np.array([x, y, z]) + P_RNG.normal(0, P_NOISE, 3)
            if F_MA > 1: obs.append((x, y, z)); x, y, z = np.mean(obs[-F_MA:], axis=0)
            env = np.array(polar(x, y) + [z] + list(goal) + [tick * s.DT * P_TS, L.RINGS[piece] / 2] + (so if s.rel else []), dtype=np.float32)
            if action is None or tick % s.repeat == 0:
                with torch.no_grad():
                    action = s.policy.select_action({'observation.state': torch.tensor(state).unsqueeze(0).to(s.dev),
                                                      'observation.environment_state': torch.tensor(env).unsqueeze(0).to(s.dev)}).cpu().numpy().flatten()
            a_ = np.array(action[:6], float); cmd = a_ if (cmd is None or P_LAG <= 0) else cmd + (s.DT / (P_LAG + s.DT)) * (a_ - cmd); c_ = cmd + P_OFF
            if s.rz or RESID_FIXED:   # 放した(ハンドが 50° 未満で持ったあと、60° を越えた)ときから、HOLD 周期ごとに Δ を決めて足す
                gd = math.degrees(s.js['gripper']); rz_open |= gd > 60; rz_held |= rz_open and gd < 50
                if rz_t0 is None and rz_held and gd > 60: rz_t0 = tick
                if rz_t0 is not None:
                    if RESID_FIXED and (tick - rz_t0) % RZ.HOLD == 0: rz_d = RZF[min((tick - rz_t0) // RZ.HOLD, len(RZF) - 1)]
                    elif (tick - rz_t0) % RZ.HOLD == 0:
                        T = K.fk(s.q()); rl = T[:3, :3].T @ (np.array(s.pos[piece]) - T[:3, 3])
                        f = RZ.features(rl, (tick - rz_t0) * s.DT, state[:5], a_[:5], state[5], L.RINGS[piece] / 2); rz_d, raw, lp = s.rz.act(f)
                        s.rz_rows.append([tick, *f, *raw, lp])
                    c_ = c_.copy(); c_[:5] += rz_d
            if P_DROOP or P_GCOMP:   # サーボのたれ・重力補償(上の PERT の説明)
                gd = math.degrees(s.js['gripper']); d_open |= gd > 60; d_held |= d_open and gd < 50; d_done |= d_held and gd > 60
                tg = SGV.tau_g(s.q(), s.js['gripper'], RING_KG[piece] if d_held and not d_done else 0.0, EST_REL[piece]); c_ = c_.copy()
                if P_DROOP: c_[:5] -= tg / P_DROOP
                if P_GCOMP: c_[:5] += tg / P_GCOMP
            if P_PAUSE and P_PAT != 'lift' and not p_done:   # 上の PERT の説明(pat)
                cg = math.degrees(c_[5]); p_min = min(p_min, cg)
                if (P_PAT == 'close' and cg < 85) or (P_PAT == 'open' and p_min < -5 and cg > 3):
                    p_done = True; s.cmd_q = s.q(); s.cmd_g = math.radians(p_min) if P_PAT == 'open' else s.js['gripper']; p0 = s.now(); rows_ = []
                    for i_ in range(int(round(P_PAUSE / s.DT))):
                        w0 = time.time()
                        while s.now() < p0 + i_ * s.DT:
                            time.sleep(0.002)
                            if time.time() - w0 > 60: print('止めている間に、シミュレーションの時刻が進まない', flush=True); sys.exit(4)
                        s._send(); rows_.append([s.now() - p0, *s.q(), s.js['gripper'], *s.pos[piece]])
                    while s.now() < p0 + P_PAUSE: time.sleep(0.002)
                    t0 += s.now() - p0; print(f'  止めた({P_PAT}): {tick * s.DT:.2f} 秒目、{P_PAUSE:.1f} 秒間', flush=True)
                    if trace:
                        with open(trace.name + '.pause.csv', 'w') as f_: f_.write('t,' + ','.join(K.ARM) + ',gripper,x,y,z\n'); f_.writelines(','.join(f'{v:.5f}' for v in r_) + '\n' for r_ in rows_)
            s.cmd_q = c_[:5]; s.cmd_g = float(c_[5]); s._send()
            if trace: trace.write(','.join(f'{v:.4f}' for v in [tick * s.DT, *state, *env[:6], *action, *([v for n in NAMES for v in s.pos[n]] if TRACE_RINGS else [])]) + '\n')
            tick += 1
            T = K.fk(s.q()); ph = T[:3, 3]
            gx = L.PAN_XY[0] + goal[1] * math.cos(goal[0]); gy = L.PAN_XY[1] + goal[1] * math.sin(goal[0])
            near = math.hypot(ph[0] - gx, ph[1] - gy) < 0.12
            q_now = s.q(); still = q_prev is None or np.degrees(np.abs(q_now - q_prev)).max() < END_STILL; q_prev = q_now
            at_top = math.degrees(s.js['gripper']) > 60 and ph[2] > (END_Z if END_Z > 0 else L.Z_CARRY - 0.03) and near and (END_STILL <= 0 or still)
            top = top + 1 if at_top else 0
            if tick * s.DT > 10.0 and top >= 10: return tick * s.DT
        return None
def recover(node, rod, piece, q_start, home):
    """gretry: 空の手のあと、台本で手の始めの姿勢へ戻す。開く → 40 mm 真上 → 元の棒の上(Z_CARRY)→ q_start(home なら go_home)"""
    th = L.ANG[rod]; pt = L.grasp_point(L.RINGS[piece]); node.tag = '空の手のあと開く'; node.hand(L.OPEN, 0.5)
    T = K.fk(node.q()); w = T[:3, :3] @ pt + T[:3, 3]
    q1 = L.hand_q(th, [w[0], w[1], w[2] + 0.04], pt, node.q()); node.tag = '空の手のあと真上へ'; node.path([q1], 1.0)
    q2 = L.hand_q(th, [*L.rod_xy(rod), L.Z_CARRY], pt, q1); node.tag = '空の手のあと元の棒の上へ'; node.path([q2], 1.0)
    if home: L.go_home(node)
    else: node.tag = '空の手のあと手の始めの姿勢へ'; node.path([q_start], 2.5)
    node.hold(0.5)
def home_check(node, state, trial, trace):
    """2026-12-07: 7 手を終えたあとの go_home で、コマが動くかを確かめる(HOME_CHECK=1)"""
    P0 = L.poses(); rows = []; send = node._send
    def send_log():
        send(); rows.append([node.now(), *node.q(), node.js.get('gripper', 0.0), *[v for n in NAMES for v in node.pos.get(n, (math.nan,) * 3)]])
    node._send = send_log
    try: L.go_home(node)
    finally: node._send = send
    node.hold(1.0); P1 = L.poses(); bad, _ = check(state)
    if trace:
        with open(os.path.join(trace, f'trial{trial}_home.csv'), 'w') as f:
            f.write('t,' + ','.join(K.ARM) + ',gripper' + ''.join(f',{n}_x,{n}_y,{n}_z' for n in NAMES) + '\n')
            f.writelines(','.join(f'{v:.5f}' for v in r) + '\n' for r in rows)
    tilt = lambda ax: math.degrees(math.acos(min(1, abs(ax[2]))))
    msg = '  '.join(f'{n} xy {math.hypot(P1[n][0][0] - P0[n][0][0], P1[n][0][1] - P0[n][0][1]) * 1000:.2f} mm 高さ {(P1[n][0][2] - P0[n][0][2]) * 1000:+.2f} mm 傾き {tilt(P1[n][1]):.1f}°' for n in NAMES)
    print(f'  {trial}回目 戻る動き(HOME_RETRACT={int(L.HOME_RETRACT)}): {msg}  判定 {"OK" if not bad else "NG " + " / ".join(bad)}', flush=True)
def check(state):
    P = L.poses(); bad = []
    for rod, stack in state.items():
        x, y = L.rod_xy(rod)
        for k, n in enumerate(stack):
            p, ax = P[n]; e = math.hypot(p[0] - x, p[1] - y) * 1000; dz = (p[2] - L.BASE_T - k * L.H) * 1000; tl = math.degrees(math.acos(min(1, abs(ax[2]))))
            if e >= L.CHECK_MM or abs(dz) >= 4 or tl >= 3: bad.append(f'{n}(棒から {e:.1f} mm、高さ {dz:+.1f} mm、傾き {tl:.1f}°)')
    return bad, P
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model-path', required=True); ap.add_argument('--trials', type=int, default=2)
    ap.add_argument('--src', type=int, default=-60); ap.add_argument('--dst', type=int, default=60)
    ap.add_argument('--jitter', type=float, default=0.0); ap.add_argument('--timeout', type=float, default=70.0)
    ap.add_argument('--repeat', type=int, default=2); ap.add_argument('--ensemble', type=float, default=0.01); ap.add_argument('--trace', default=None)
    ap.add_argument('--off-r', type=float, default=None, help='始めのコマを、棒から外側(土台から遠い側)へこの mm だけずらす(ばらつきの代わり)')
    ap.add_argument('--rel', action='store_true', help='so101_features_rel.py の入力(手の始めのずれ 2個を足す)で学習したモデル')
    ap.add_argument('--moves', type=int, default=7, help='この手数で打ち切る')
    a = ap.parse_args()
    src, dst = ROD[a.src], ROD[a.dst]; aux = [r for r in L.ANG if r not in (src, dst)][0]
    if a.trace: os.makedirs(a.trace, exist_ok=True)
    rclpy.init(); node = Runner(a)
    results, n_moves = [], 0
    for trial in range(1, a.trials + 1):
        node.hand(L.OPEN, 0.5)
        if L.HOME_Q: L.go_home(node)          # 始めの姿勢: たたんだ姿勢(見本と同じ。2026-12-02 g3e)
        else: node.path([L.hand_q(0, [*L.rod_xy('rod_0'), L.Z_CARRY], L.grasp_point(0.037), None)], 3.0)   # 始めの姿勢(見本と同じ)
        if math.degrees(node.js['gripper']) < 80: print(f'ハンドが開かない(開く指令のあと {math.degrees(node.js["gripper"]):.1f}°)。シミュレーションを起こし直すこと', flush=True); sys.exit(3)
        L.setup({}); x0, y0 = L.rod_xy(src); j = lambda: random.uniform(-a.jitter, a.jitter) / 1000
        if a.off_r is not None:
            u = math.atan2(y0 - L.PAN_XY[1], x0 - L.PAN_XY[0]); x0 += a.off_r / 1000 * math.cos(u); y0 += a.off_r / 1000 * math.sin(u)
        for k, n in enumerate(NAMES): L.spawn(n, n, x0 + j(), y0 + j(), L.BASE_T + k * L.H + 0.001)
        node.hold(1.5); t_wait = time.time()
        while not all(n in node.pos for n in NAMES):
            time.sleep(0.1); assert time.time() - t_wait < 20, '/hanoi/<コマ> が届かない(so101_pose_pub.py は起動しているか)'
        state = {src: list(NAMES), dst: [], aux: []}; done = 0; t0 = node.now(); why = ''
        for k, (p, q) in enumerate(solve(3, src, dst, aux), 1):
            n = state[p][-1]; gx, gy = L.rod_xy(q); goal = polar(gx, gy) + [L.BASE_T + len(state[q]) * L.H]
            tr = open(os.path.join(a.trace, f'trial{trial}_move{k}.csv'), 'w', buffering=1) if a.trace else None
            if node.rz and a.trace: os.makedirs(os.path.join(a.trace, 'rz'), exist_ok=True); node.rz_path = os.path.join(a.trace, 'rz', f'trial{trial}_move{k}.csv')
            node.est_pre = (*L.rod_xy(p), L.BASE_T + (len(state[p]) - 1) * L.H)   # est=1 のときだけ使う: 元の棒の中心と段の高さ
            q_start = np.array(node.cmd_q if node.cmd_q is not None else node.q(), float); r_try = 0
            while True:
                node.can_retry = r_try < P_GRETRY; sec = node.run_move(n, goal, tr)
                if sec != 'EMPTY': break
                r_try += 1; node.retry_n += 1
                if tr: tr.close(); fn = os.path.join(a.trace, f'trial{trial}_move{k}.csv'); os.rename(fn, f'{fn}.empty{r_try}'); tr = open(fn, 'w', buffering=1)
                try: recover(node, p, n, q_start, k == 1 and bool(L.HOME_Q))
                except RuntimeError as ex: print(f'  やり直しの台本で腕の計算が合わない: {ex}', flush=True); sec = None; break
                P0 = node.pos[n]; rx, ry = L.rod_xy(p); print(f'  やり直し {r_try} 回目を始める(コマ {n} は元の棒の中心から {math.hypot(P0[0] - rx, P0[1] - ry) * 1000:.1f} mm)', flush=True)
            if tr: tr.close()
            state[p].pop(); state[q].append(n); node.hold(1.0)
            bad, P = check(state); e = math.hypot(P[n][0][0] - gx, P[n][0][1] - gy) * 1000
            if sec is None: bad = ['時間切れ'] + bad
            print(f'  {trial}回目 {k}手目 {n}: {p} -> {q} ({len(state[q]) - 1}段目へ) {"OK" if not bad else "NG " + " / ".join(bad)}  置いたコマの棒からのずれ {e:.1f} mm  {sec if sec is None else round(sec, 1)}秒', flush=True)
            if bad: why = f'{k}手目'; break
            done += 1
            if k >= a.moves: break
        if HOME_CHECK and done == 7 and L.HOME_Q: home_check(node, state, trial, a.trace)
        n_moves += done; results.append(done == 7)
        print(f'{trial}回目: {"成功" if results[-1] else "失敗 (" + why + ")"} ({done}/7手、{node.now() - t0:.0f}秒)', flush=True)
    print(f'RESULT 元 {a.src}度 -> 先 {a.dst}度: {sum(results)}/{len(results)} 回成功(手の成功 {n_moves}/{len(results) * 7})' + (f'  空の手 {node.gchk_n}  やり直し {node.retry_n}' if P_GRETRY else ''), flush=True)
    node.close(); rclpy.shutdown()
if __name__ == '__main__': main()
