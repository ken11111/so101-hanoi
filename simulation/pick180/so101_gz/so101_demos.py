#!/usr/bin/env python3
"""[so101_gz 用] 学習用の見本を作る。棒に刺すハノイの塔(3個、7手、台座付きの棒)を、プログラム(so101_lib の pick / lift / place)で解きながら、
1手(コマ1個を運ぶ動き)ごとに 1本の rosbag に記録する。hanoi_rod/st_demos.py と同じ考え方(そのファイルは変えない)。
  使い方(コンテナの中。シミュレーションと so101_pose_pub.py の起動中に): python3 so101_demos.py [解く回数=30] [保存先=~/dataset/rosbags/so101_hanoi]
- 指令は 20Hz、1点の軌道(time_from_start 0.1 秒)で送る。rosbag の時刻はシミュレーションの時刻(--use-sim-time)
- つかむときは、コマの位置(測った値)を狙う。置く先の上で、ハンドから見たコマの位置を測り直してから下ろす
- 始めに刺すコマの位置を 1個ずつ ±JIT ずらす。元と先の組み合わせ 6通りを順に使う
- 1手でも失敗したら(置いたコマが棒の中心から 7 mm 以上、高さのずれ 4 mm 以上、傾き 3°以上、ほかのコマが 5 mm 以上動いた、腕の計算が合わない)、
  その手の記録を <保存先>_bad に移して、その回を打ち切る
- 1手ごとのフォルダ(s<回>_m<手>)に、rosbag と meta.json(運んだコマ、半径、置く目標、成功したか)を入れる
"""
import json, math, os, random, signal, subprocess, sys, time
sys.path.insert(0, '/workspace/pick180/so101_gz')
import numpy as np, rclpy
import so101_lib as L
N_SOLVE = int(sys.argv[1]) if len(sys.argv) > 1 else 30
OUT = os.path.expanduser(sys.argv[2] if len(sys.argv) > 2 else '~/dataset/rosbags/so101_hanoi'); BAD = OUT.rstrip('/') + '_bad'
JIT = 0.005
NO_IDLE = int(os.environ.get('NO_IDLE', 0))
LAYOUTS = [('rod_m60', 'rod_p60'), ('rod_p60', 'rod_m60'), ('rod_m60', 'rod_0'), ('rod_0', 'rod_m60'), ('rod_p60', 'rod_0'), ('rod_0', 'rod_p60')]
NAMES = list(L.RINGS)
TOPICS = ['/joint_states', '/arm_controller/joint_trajectory', '/gripper_controller/joint_trajectory'] + [f'/hanoi/{n}' for n in NAMES]
def solve(n, a, b, c): return [] if n == 0 else solve(n - 1, a, c, b) + [(a, b)] + solve(n - 1, c, b, a)
def check(state, before, moved):
    P = L.poses(); bad = []
    for rod, stack in state.items():
        x, y = L.rod_xy(rod)
        for k, n in enumerate(stack):
            p, ax = P[n]; e = math.hypot(p[0] - x, p[1] - y) * 1000; dz = (p[2] - L.BASE_T - k * L.H) * 1000; tl = math.degrees(math.acos(min(1, abs(ax[2]))))
            if e >= L.CHECK_MM or abs(dz) >= 4 or tl >= 3: bad.append(f'{n}(棒から {e:.1f} mm、高さ {dz:+.1f} mm、傾き {tl:.1f}°)')
    others = max(np.hypot(*(P[m][0][:2] - before[m][0][:2])) * 1000 for m in NAMES if m != moved)
    if others >= 5: bad.append(f'ほかのコマが {others:.1f} mm 動いた')
    return bad, P
os.makedirs(OUT, exist_ok=True); os.makedirs(BAD, exist_ok=True)
rclpy.init(); arm = L.Arm()
have = [d for d in os.listdir(OUT) if d.startswith('s')]
n_ok = len([d for d in have if d.endswith('_m7')]); tries = max([int(d[1:4]) for d in have], default=0); first = tries; n_moves = 0
while n_ok < N_SOLVE and tries - first < N_SOLVE * 2:
    src, dst = LAYOUTS[tries % len(LAYOUTS)]; tries += 1
    aux = [r for r in L.ANG if r not in (src, dst)][0]
    arm.hand(L.OPEN, 0.5)
    if L.HOME_Q: L.go_home(arm)          # 始めの姿勢: たたんだ姿勢(2026-12-02 g3e。HOME_Q を決めたとき)
    else: arm.path([L.hand_q(0, [*L.rod_xy('rod_0'), L.Z_CARRY], L.grasp_point(0.037), None)], 3.0)   # 始めの姿勢: 真ん中の棒の上
    L.setup({}); x0, y0 = L.rod_xy(src)
    for k, n in enumerate(NAMES): L.spawn(n, n, x0 + random.uniform(-JIT, JIT), y0 + random.uniform(-JIT, JIT), L.BASE_T + k * L.H + 0.001)
    arm.hold(1.5)
    state = {src: list(NAMES), dst: [], aux: []}; tag = f's{tries:03d}'; ok = True; t0, w0 = arm.now(), time.time()
    for k, (a, b) in enumerate(solve(3, src, dst, aux), 1):
        n = state[a][-1]; before = L.poses(); ep = os.path.join(OUT, f'{tag}_m{k}')
        rlog = f'/tmp/so101_rec_{tag}_m{k}.log'
        with open(rlog, 'w') as rf:
            rec = subprocess.Popen(['ros2', 'bag', 'record', '--use-sim-time', '-o', ep] + TOPICS, stdout=rf, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
        time.sleep(1.5)
        if NO_IDLE:                            # 記録が /joint_states・腕とハンドの指令を購読した(記録のログに「Subscribed to topic」が出た)のを確かめ(最長 10 秒)、さらに 0.5 秒待つ。待つ間は指令を出さない
            w = time.time(); need = TOPICS[:3]   # 1.5 秒だけ(t22b)では 42 手中 3 手、腕の指令の購読の数を見る形(t22c)でも 2 手で、回り始めが記録から欠けた(2026-12-02)
            while time.time() - w < 10:
                txt = open(rlog, errors='ignore').read()
                if all(f"Subscribed to topic '{t}'" in txt for t in need): break
                time.sleep(0.05)
            else: print(f'    [注意] 記録の購読を 10 秒待っても確かめられなかった({tag}_m{k})', flush=True)
            time.sleep(0.5)
        if not NO_IDLE: arm.hold(0.5)         # 記録が立ち上がるまで(NO_IDLE=1 では指令を出さずに待つ。学習データの手の始めに、止まったまま指令を出す時間を作らない。2026-12-02 g3e)
        why = ''; info = ''
        L.fx_begin(arm)                       # PLACE_FIXED があれば、この手の放したあとに決まった補正の表を足す(2026-12-07。空なら何もしない)
        try:
            pt, down, g = L.pick(arm, a, len(state[a]) - 1, L.RINGS[n], name=n)
            L.lift(arm, a, L.RINGS[n], down, pt)
            rel, ax = L.in_hand(arm, n)
            info = f'閉じた角度 {g:5.1f}°  持ち上げたあとのコマ(ハンドから): 指先の向き {-(rel[2] - pt[2]) * 1000:+5.1f} mm、固定の指の向き {(rel[0] - pt[0]) * 1000:+5.1f} mm' + (f'  ずらして下ろした(半径, 接線) {arm.pick_fix} mm' if getattr(arm, 'pick_fix', None) else '') + (f'  運ぶ姿勢(高さ mm, 下向き°, 手首°) {arm.carry_info}' if getattr(arm, 'carry_info', None) else '')
            L.place(arm, b, len(state[b]), rel, n)
        except Exception as e:
            why = f'止まった: {e}'
        arm.hold(1.5)                          # 最後の指令に関節が追いつくまで記録を続ける
        os.killpg(os.getpgid(rec.pid), signal.SIGINT); rec.wait(timeout=30)
        L.fx_end(arm)                         # 記録を止めてから補正をやめる(推論でも、手が終わるまで補正が残る)
        state[a].pop(); state[b].append(n)
        bad, P = check(state, before, n)
        if why: bad = [why] + bad
        gx, gy = L.rod_xy(b); p = P[n][0]
        ok = not bad
        json.dump({'piece': n, 'radius': L.RINGS[n] / 2, 'from_rod': a, 'to_rod': b, 'from_level': len(state[a]), 'to_level': len(state[b]) - 1,
                   'goal_xy': [gx, gy], 'goal_z': L.BASE_T + (len(state[b]) - 1) * L.H, 'pan_xy': list(L.PAN_XY),
                   'placed_error_mm': math.hypot(p[0] - gx, p[1] - gy) * 1000, 'success': ok}, open(os.path.join(ep, 'meta.json'), 'w'))
        print(f'  {tag} {k}手目 {n}: {a} -> {b}({len(state[b]) - 1}段目) 置いたあとの棒からのずれ {math.hypot(p[0] - gx, p[1] - gy) * 1000:.1f} mm {"OK" if ok else "NG " + "、".join(bad)}  {info}  [{"、".join(getattr(arm, "place_track", []))}]', flush=True)
        if not ok:
            os.rename(ep, os.path.join(BAD, f'{tag}_m{k}_{int(time.time())}')); break
        n_moves += 1
    n_ok += ok
    print(f'{tag} {src} -> {dst}: {"成功" if ok else "失敗(失敗した手より前の記録は残す)"} シミュレーションの時間 {arm.now() - t0:.0f}秒、実時間 {time.time() - w0:.0f}秒(成功 {n_ok}/{N_SOLVE} 回)', flush=True)
print(f'done: {n_ok} 回ぶん(今回 {n_moves} 手)を記録 -> {OUT}', flush=True)
arm.close(); rclpy.shutdown()
