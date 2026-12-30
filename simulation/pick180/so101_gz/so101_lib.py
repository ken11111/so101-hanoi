#!/usr/bin/env python3
"""[so101_gz 用] 棒に刺すハノイの塔の、共通の部品(物の出し入れ、位置の読み取り、腕、つかむ・置く動き)。シミュレーションの時刻で数える。
  配置: 棒 3本を、土台の回る軸から R_ROD の、ANG の角度に立てる。ハンドは指を土台から外向きに、水平から PITCH 下向き、閉じる向きは接線(SIDE)。
  つかむ: 棒の真上(運ぶ高さ Z_CARRY)から、開いたハンドを真下へ下ろし、コマを手のひら・固定の指から GAP 離れた所に入れて閉じる。
  置く: 閉じたあとに測った「ハンドから見たコマの位置」を使って、置く先の棒の真上へ運び、下ろして開く。
"""
import math, re, subprocess, sys, threading, time, numpy as np
sys.path.insert(0, '/workspace/pick180/so101_gz')
import so101_kin as K
import rclpy, rclpy.executors
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
HERE = '/workspace/pick180/so101_gz'
PAN_XY = (0.0388353, 0.0)       # 土台が回る軸の位置(URDF の shoulder_pan の原点。土台のリンクの原点から 38.8 mm 前)
import os as _os
R_ROD = float(_os.environ.get('R_ROD', 0.25))   # 棒の、回る軸からの距離(段階 1 の 0.28 m は、リンクの原点から。回る軸からは 0.24 m)。2026-11-28: 0.25 では床の高さで手首の余りが 2.6°(中のコマ)なので、確かめ用に切り替えられるようにした。既定は今までと同じ
ANG = {'rod_m60': -60, 'rod_0': 0, 'rod_p60': 60}
RINGS = {'ring_l': 0.045, 'ring_m': 0.037, 'ring_s': 0.030}     # 名前: 外径[m]。大きい順
H = 0.046                      # コマの高さ
PITCH = math.radians(5); SIDE = 1.0
import os
GAP = float(os.environ.get("GAP", 0.009))   # つかみに行くときの、手のひらとのすき間[m]
GAP_X = float(os.environ.get("GAP_X", 0.003))   # つかみに行くときの、固定の指とのすき間[m]。閉じるとコマはこの量だけ固定の指へ引き寄せられるので、穴と棒のすき間(7 mm)より十分小さくする(9 mm では 45 mm のコマが棒に押されて 14〜21° 傾いた。2026-11-20)
GAP_XM = float(os.environ.get('GAP_XM', GAP_X))   # 外径 36〜41 mm(37 mm)のコマだけの、固定の指とのすき間[m]。2026-11-29: 閉じると中のコマが大の上を 3〜5 mm すべり、大を引きずる・浮かせる(PLAN.md「引きずりの確かめ」)ので、すべる量を減らす確かめ用。既定は GAP_X と同じ
ZG = float(os.environ.get("ZG", 0.023))   # つかむときの、ハンドの中央の面の、コマの底からの高さ。コマの高さの中央(重さの中心)。30 mm では 45 mm のコマが手の中で 21° 傾いた(2026-11-20)
BASE_T = 0.015                 # 棒の台座の厚さ(コマは台座の上に置かれる。hanoi_rod/print3d/rod_base_flat.scad と同じ)
Z_CARRY = 0.185                # 運ぶときの、ハンドの中央の面の高さ(コマの底 = 162 mm。棒の先 = 台座 15 + 125 = 140 mm より上)
PALM = 0.037
# 2026-11-22 に足した切り替え(指定しなければ、今までと同じ):
RING_SDF = os.environ.get('RING_SDF', '')           # '_g' で溝付きのコマ(sdf/ring_*_g.sdf。make_ring_so101.py groove)
GAP_L = float(os.environ.get('GAP_L', GAP))          # 45 mm のコマをつかむときの、手のひらとのすき間[m](小さくすると深くつかむ)
GAP_S = float(os.environ.get('GAP_S', GAP))          # 外径 36 mm 以下(30 mm)のコマをつかむときの、手のひらとのすき間[m]。2026-11-29: 溝 28 mm では持ち上げる間に手のひら側へ約 5 mm ずれて傾く(PLAN.md「小さいコマが手の中で傾く手の原因」)ので、ずれたあとの深さで初めからつかむ確かめ用。既定は今までと同じ
LIFT_DT = float(os.environ.get('LIFT_DT', 0.25))     # 持ち上げるとき、10 mm あたりの時間[s]
CARRY_SEC = float(os.environ.get('CARRY_SEC', 3.0))  # 置く先の棒の上へ運ぶ時間[s]
CHECK_MM = float(os.environ.get('CHECK_MM', 7.0))    # 判定: 棒の中心からのずれの上限[mm]
PRESHIFT_S = float(os.environ.get('PRESHIFT_S', 0.0))   # >0: 外径 36 mm 未満(小)のコマを、つかむ高さまで下ろしたあと、ハンドを閉じる向き(手の +x、水平)へこの量[m]動かして、固定の指をコマに寄せてから閉じる。2026-11-30、分析/2026-11-30_置いたずれの統計.md 8章。既定 0 は今までと同じ
PICK_FIX = float(os.environ.get('PICK_FIX', 0.0))       # >0: 見本で、つかみに行くハンドを最大この量[m]わざとずらして下ろし、つかむ高さで測ったコマの中心へ寄せてから閉じる(2026-11-23)
PICK_FIX_P = float(os.environ.get('PICK_FIX_P', 0.5))   # その割合
PLACE_HOLD = float(os.environ.get('PLACE_HOLD', 0.5))   # 置いて開いたあと、上げるまで待つ秒(開きながら上げると、溝付きの小さいコマが手と一緒に上がることがある。2026-11-24)
import random as _rnd
PLACE_Z = {k: float(v) / 1000 for k, v in (kv.split(':') for kv in os.environ.get('PLACE_Z', '').split(',') if kv)}   # 置くとき放すコマの底の、置く面からの高さ[mm]をコマごとに(例 ring_s:1,ring_m:3,ring_l:3)。無い分は 3 mm(今までと同じ)。2026-11-26
PLACE_CLEAR = float(os.environ.get('PLACE_CLEAR', 0)) / 1000   # >0: 開いたあと、指令を実際の角度に合わせ(押し付け続けないため)、固定の指の一番近い所を コマの軸から 半径 + この量 まで水平に離してから真上へ上げる。0 は今までと同じ(下ろした道を戻る)。2026-11-26(logs/dbg_place_prec.sh で 36/36、ずれ 0.6〜4.2 mm)
# 見本の待ちを短くする確かめ用(2026-11-27。既定は今までと同じ): 運ぶ先の上での測り直しの回数、下ろす 1区切りの長さ[mm]、閉じたあとに待つ秒
CARRY_FIX_N = int(os.environ.get('CARRY_FIX_N', 2)); DESC_STEP = float(os.environ.get('DESC_STEP', 20)) / 1000; GRIP_WAIT = float(os.environ.get('GRIP_WAIT', 0.5))
CLEAR_YAW = int(os.environ.get('CLEAR_YAW', 1))   # 1: 離す動きの各点で、手の向きを土台の回りに合わせる(2026-11-27。0 は前の固定)
SLIDE_OPEN = int(os.environ.get('SLIDE_OPEN', 0))   # 1: 開きながら横へ離し、待たずに上げる(2026-11-28。モデルの失敗の形を台本で再現する確かめ用。PLACE_CLEAR=0 なら横へは動かさない)
SLIDE_PAN = float(os.environ.get('SLIDE_PAN', 0))   # SLIDE_OPEN=1 のとき、横へ離す代わりに、開く間に土台だけをこの角度[度]回す(モデルの失敗の形。2026-11-28)
REL_REST = {k: (float(a) / 1000, float(b) / 1000) for k, a, b in (kv.split(':') for kv in os.environ.get('REL_REST', '').split(',') if kv)}   # 'コマ:x:z'[mm] で、置くとき、測ったコマの位置の代わりに、開いたあとコマが落ち着く所(開く前の手から見た x 閉じる向き・z 深さ。y は測った値)を棒の中心へ合わせる(2026-11-29。溝 28 mm で、開くとコマがこの所へ戻る。logs/dbg_release_shift.py)。空は今までと同じ
PLACE_OFS = {k: (float(a) / 1000, float(b) / 1000) for k, a, b in (kv.split(':') for kv in os.environ.get('PLACE_OFS', '').split(',') if kv)}   # 'コマ:x:z'[mm] で、置くとき、測った手の中のコマの位置にこの量(手から見た x 閉じる向き・z 深さ)を足した点を棒の中心へ合わせる = コマは棒の中心から手から見て (−x, −z) の所で放される。開く間・離す動きでコマが決まった向きへ動く分を先に打ち消す(2026-12-01、分析/2026-12-01_大の置いたずれの元.md)。離す動き・上げる線は測った位置のまま。空は今までと同じ
PICK_ROT = [float(v) for v in os.environ.get('PICK_ROT', '3.0:3.0').split(':')]   # つかみに行くとき、つかむ棒の上へ回る時間[秒]を、手ごとにこの範囲から一様に選ぶ。既定は今までと同じ 3.0 秒(2026-12-02、PLAN.md「a・b を調べる」: お手本で回る時間がいつも同じだと、時刻だけで下ろし始めを決める近道ができる)
PICK_PAUSE = [float(v) for v in os.environ.get('PICK_PAUSE', '0:0').split(':')]   # 回りきってから下ろし始めるまでの間[秒]を、手ごとにこの範囲から一様に選ぶ。既定は 0(今までと同じ)
HOME_Q = [float(v) for v in os.environ['HOME_Q'].split(',')] if os.environ.get('HOME_Q') else None   # 各回の初めの姿勢[rad](腕 5 関節)。空は今までと同じ(真ん中の棒の上から始める)。2026-12-02 g3e: たたんだ姿勢(実機で合わせやすい)
VIA_Q = [float(v) for v in os.environ.get('VIA_Q', '-0.8,0.6,1.2,0.0').split(',')]   # たたんだ姿勢と棒の上の間で通る、土台の上の高い所(肩・肘・手首曲げ・手首回し。土台の向きはそのつど決める)
HOME_SEC = float(os.environ.get('HOME_SEC', 3.0))   # たたんだ姿勢 ⇔ 棒の上 の時間[s]
HOME_RETRACT = os.environ.get('HOME_RETRACT') == '1'   # 1: たたんだ姿勢へ戻るとき、先に肩と肘だけを VIA_Q へ引き(手首曲げ・回りはそのまま)、そのあと VIA_Q → HOME_Q(2026-12-07。今の道は手首曲げを肩・肘と同時に動かすため、固定側の指の先が塔の上の小に 8〜11 mm 入る。分析/2026-12-07_戻る動きの小との当たり.md の V2)。空・0 は今までと同じ
PLACE_FIXED = os.environ.get('PLACE_FIXED', '')   # 2026-12-07: 放したあとに足す決まった補正の表(csv、1 行 = 放してからの 0.2 秒ごと、列 = 関節 5 つの Δ[rad]。logs/rlc2_fixed_delta.csv)。お手本の台本が fx_begin(arm) を呼んだ手だけ効く(推論は呼ばない)。空なら今までと同じ
PF_TAB = np.atleast_2d(np.loadtxt(PLACE_FIXED, delimiter=',')) if PLACE_FIXED else None; PF_STEP = 0.2
VIA_UP = float(os.environ.get('VIA_UP', 0)) / 1000   # >0: たたんだ姿勢からつかみに行くとき、高い所(VIA_Q)と棒の上の間に、棒の上 Z_CARRY + この量[mm] の点を足す(2026-12-02 t22: 足さないと、指先が塔の上の高さで横から入って小を落とした)。0 は足さない
PICK_SPEED = float(os.environ.get('PICK_SPEED', 0))   # >0: つかみに行くとき、つかむ棒の上へ回る時間を 回る角度/この速さ[度/秒](最短 1.0 秒)にする。0 は今までと同じ(PICK_ROT)。2026-12-02 g3e: CRANE+ と同じく角度に比例させる
CARRY_SPEED = float(os.environ.get('CARRY_SPEED', 0))   # >0: 置く先の棒の上へ運ぶ時間を 回る角度/この速さ[度/秒](最短 2.5 秒)にする。0 は今までと同じ(CARRY_SEC)
OPEN_WITH_PATH = int(os.environ.get('OPEN_WITH_PATH', 0))   # 1: つかみに行く始めのハンドを開く指令(1.3 秒、腕は止まったまま)をやめ、回る道と同時に開く。手の始めに止まった時間を作らない(2026-12-02 g3e)
def fx_begin(arm):
    """この手から、放したあとに決まった補正の表を足す(PLACE_FIXED が空なら何もしない)。1 手の始めに呼ぶ"""
    arm.pf = dict(open=False, held=False, t0=None, d=np.zeros(5)) if PF_TAB is not None else None
def fx_end(arm):
    """補正をやめる(次に送る指令から、表の値を足さない)。1 手の記録の終わりに呼ぶ"""
    arm.pf = None
def go_home(arm):
    """今の姿勢から、土台の上の高い所(VIA_Q)を通って、たたんだ姿勢 HOME_Q へ(HOME_SEC 秒)"""
    q = arm.cmd_q if arm.cmd_q is not None else arm.q(); arm.tag = 'たたんだ姿勢へ'
    pre = [[float(q[0])] + VIA_Q[:2] + [float(q[3]), float(q[4])]] if HOME_RETRACT else []
    arm.path(pre + [[float(q[0])] + VIA_Q, HOME_Q], HOME_SEC); arm.at_home = True
CLEAR_BACK = {k: float(v) / 1000 for k, v in (kv.split(':') for kv in os.environ.get('CLEAR_BACK', '').split(',') if kv)}   # 'コマ:mm' で、置いて開いたあと、横へ離す前に、手をこの量だけ手のひら側の向き(手の +z を水平にした向き)へ下げる(2026-11-29。小を手のひらの近くでつかむ t14 で、横へ離す間に小が押されて最大 3.3 mm 動いた)。空は今までと同じ
OPEN_SEC = float(os.environ.get('OPEN_SEC', 1.0))   # 置いて開く時間[s](2026-11-28。C2 の確かめ用。1.0 は今までと同じ)
TRACE_DIR = os.environ.get('TRACE_DIR', '') == '1'   # 1 で、置く段ごとのコマのずれを gripper_link の x・z(放す前の手の向き、mm)でも残す(2026-12-09 引きずりの向きの確かめ。既定は今までと同じ)
OPEN_MID = [float(v) for v in os.environ.get('OPEN_MID', '').split(':') if v]   # '角度:秒' で、置いて開くとき、いったんその角度[度]まで開いて秒だけ待ってから開ききる(C2 の確かめ用。空は今までと同じ)
CARRY_VAR = [float(v) for v in os.environ.get('CARRY_VAR', '0,0,0').split(',')]   # 見本で、運ぶ間(回る間)の腕の姿勢を手ごとにわざと変える: 高さ ±mm、下向きの角度 ±度、手首の回り ±度。下ろす前に元の姿勢へ戻す(2026-11-25)
_VAR = [0.0, 0.0]   # hand_q に足す(下向きの角度、手首の回り)[rad]
DEPTH_PUSHED = float(os.environ.get('DEPTH_PUSHED', 0.077))   # 押し出されるコマの中心の深さ(gripper_link の原点から)
OPEN, CLOSE = 95.0, -10.0      # ハンドの角度[度]。開くのは上限(100°)より 5° 手前にする(上限を越えた所で、指が動かなくなったことがある。2026-11-20)
PAN_SIGN = 1.0 if K.fk([0.3, 0, 0, 0, 0])[1, 3] > 0 else -1.0   # 土台の関節を + に回すと、上から見て反時計回り(+1)か時計回り(-1)か

def face_x(z):
    return float(np.interp(-z, [0.041, 0.048, 0.056, 0.063, 0.071, 0.078, 0.086, 0.093, 0.101], [-0.0156, -0.0147, -0.0138, -0.0130, -0.0121, -0.0115, -0.0106, -0.0098, -0.0092]))
def grasp_point(d):
    """つかみに行くときの、gripper_link の座標での、コマの軸の上の点(ハンドの中央の面の高さ)"""
    # 外径 36 mm を超えるコマは、閉じると動く指に押されて、指先の向きへ動き、手のひらから約 77 mm の所に落ち着く(段階 1: 37 mm は 16.8〜17.2 mm、
    # 45 mm は 12.6〜13.6 mm 押し出された)。初めからその深さでつかむ(押し出されると、穴が棒に押しつけられ、持ち上げるときに傾いた。2026-11-20)
    zc = -DEPTH_PUSHED if 0.036 < d < 0.041 else -(PALM + (GAP_L if d > 0.041 else GAP_S if d <= 0.036 else GAP) + d / 2)   # 45 mm は、77 mm では重さで抜け、72 mm でも抜けたので、手のひらの近く(68.5 mm)でつかむ
    return np.array([face_x(zc) + d / 2 + (GAP_XM if 0.036 < d < 0.041 else GAP_X), 0.0, zc])

def sh(c, t=30): return subprocess.run(c, shell=True, capture_output=True, text=True, timeout=t).stdout
def spawn(name, sdf, x, y, z):
    if sdf in RINGS: sdf += RING_SDF
    return 'true' in sh(f'ign service -s /world/default/create --reqtype ignition.msgs.EntityFactory --reptype ignition.msgs.Boolean --timeout 5000 '
                        f'--req \'sdf_filename: "{HERE}/sdf/{sdf}.sdf" name: "{name}" pose: {{position: {{x: {x} y: {y} z: {z}}}}}\'')
def remove(name):
    sh(f'ign service -s /world/default/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean --timeout 3000 --req \'name: "{name}" type: MODEL\'')
def rod_xy(name): a = math.radians(ANG[name]); return PAN_XY[0] + R_ROD * math.cos(a), PAN_XY[1] + R_ROD * math.sin(a)
def poses():
    """{名前: (底の中心の位置, 軸の向き)}"""
    out = {}
    for _ in range(3):
        txt = sh('timeout 5 ign topic -e -n 1 -t /world/default/pose/info')
        for blk in txt.split('pose {')[1:]:
            m = re.search(r'name: "([^"]+)"', blk)
            if not m or m.group(1) in out: continue
            def g(k):
                mm = re.search(k + r' \{(.*?)\}', blk, re.S)
                return {a: float(b) for a, b in re.findall(r'([xyzw]): (-?[0-9.e-]+)', mm.group(1))} if mm else {}
            p, q = g('position'), g('orientation'); qx, qy, qz, qw = q.get('x', 0.0), q.get('y', 0.0), q.get('z', 0.0), q.get('w', 1.0)
            out[m.group(1)] = (np.array([p.get('x', 0.0), p.get('y', 0.0), p.get('z', 0.0)]),
                               np.array([2 * (qx * qz + qw * qy), 2 * (qy * qz - qw * qx), 1 - 2 * (qx * qx + qy * qy)]))
        if out: return out
    return out
def setup(rings_on=None):
    """棒 3本を立て、コマを積む。rings_on = {棒の名前: [コマの名前(下から)]}"""
    for n in list(RINGS) + list(ANG) + ["ring"]: remove(n)     # "ring" は grasp_check.py、grasp_h.py の円柱
    for n in ANG: spawn(n, 'rod_base', *rod_xy(n), 0.0)      # 台座付きの棒
    for rod, names in (rings_on or {}).items():
        x, y = rod_xy(rod)
        for k, n in enumerate(names): spawn(n, n, x, y, BASE_T + k * H + 0.001)

class Arm(Node):
    def __init__(s):
        super().__init__('so101_hanoi')
        # シミュレーションの時刻は、関節の角度(100 Hz)の時刻から取る。/clock(1 ms ごと)を受け取ると処理が追いつかず、時刻が遅れた(2026-11-20)
        s.js = {}; s.t_sim = 0.0
        def on_js(m):
            s.js.update(zip(m.name, m.position)); s.t_sim = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        s.create_subscription(JointState, '/joint_states', on_js, 10)
        s.pa = s.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        s.pg = s.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        s.tag = ''; s.stuck = []; s.cmd_q = None; s.cmd_g = None; s.pf = None   # s.pf: 決まった補正の状態(fx_begin で作る。None なら補正なし)
        # 受け取りは別のスレッドで回し続ける
        s.ex = rclpy.executors.SingleThreadedExecutor(); s.ex.add_node(s)
        threading.Thread(target=s.ex.spin, daemon=True).start()
        while s.now() < 1.0 or len(s.js) < 6: time.sleep(0.05)   # シミュレーションの時刻と関節の角度が届くまで待つ
    def now(s): return s.t_sim
    def close(s):
        s.ex.shutdown(); s.destroy_node()
    def wait(s, sec):
        t0 = s.now()
        while s.now() - t0 < sec: time.sleep(0.005)
    def settle(s, q, tol=1.0, limit=3.0):
        """腕が q に tol[度] 以内まで着くのを待つ(シミュレーションの時刻で最大 limit 秒)"""
        t0 = s.now()
        while s.now() - t0 < limit and np.degrees(np.abs(s.q() - np.asarray(q) - s.pf_cur())).max() > tol: time.sleep(0.005)   # 補正を足しているときは、足した先に着くのを待つ
    DT = 0.05                                 # 指令の間隔(20 Hz。CRANE+ の見本、推論と同じ)
    def pf_cur(s):
        """今足している決まった補正 Δ[rad](5)。補正なしなら 0"""
        return s.pf['d'] if s.pf is not None else np.zeros(5)
    def _pf_update(s):
        """放した時を so101_infer の RESID と同じ形で見つけ(ハンドが 60° を越え → 50° 未満で持ち → また 60° を越えた時 t0)、
        Δ = 表の floor((t − t0) / 0.2) 行目(表の終わりを越えたら最後の行)にする。時刻はシミュレーションの時刻"""
        p = s.pf; gd = math.degrees(s.js.get('gripper', 0.0)); p['open'] |= gd > 60; p['held'] |= p['open'] and gd < 50
        if p['t0'] is None and p['held'] and gd > 60: p['t0'] = s.now()
        if p['t0'] is not None: p['d'] = PF_TAB[min(int((s.now() - p['t0']) / PF_STEP + 1e-9), len(PF_TAB) - 1)]
    def _send(s):
        """今の指令(腕 s.cmd_q、ハンド s.cmd_g)を 1点の軌道として送る(time_from_start 0.1 秒。CRANE+ と同じ形)"""
        if s.cmd_q is None: s.cmd_q = s.q()
        if s.cmd_g is None: s.cmd_g = s.js.get('gripper', 0.0)
        if s.pf is not None: s._pf_update()
        for pub, names, pos in ((s.pa, K.ARM, np.asarray(s.cmd_q, float) + s.pf_cur()), (s.pg, ['gripper'], [s.cmd_g])):
            m = JointTrajectory(); m.joint_names = names; p = JointTrajectoryPoint(); p.positions = [float(v) for v in pos]
            p.time_from_start = Duration(sec=0, nanosec=100_000_000); m.points = [p]; pub.publish(m)
    def _ticks(s, sec, step):
        """sec 秒のあいだ、DT ごとに step(経過時間) を呼んで指令を送る(シミュレーションの時刻で数える)"""
        t0 = s.now(); k = 0
        while True:
            t = min(k * s.DT, sec); step(t); s._send()
            if t >= sec: return
            k += 1
            while s.now() < t0 + k * s.DT: time.sleep(0.002)
    def path(s, qs, sec, g_to=None):
        """点の並び qs を、等しい時間で、直線でつないで通る(20 Hz で 1点ずつ送る)。g_to[度] を渡すと、同じ時間でハンドもそこへ動かす(2026-11-28)"""
        if s.cmd_q is None: s.cmd_q = s.q()
        pts = [np.asarray(s.cmd_q, float)] + [np.asarray(q, float) for q in qs]; n = len(qs)
        if g_to is not None: g0 = s.cmd_g if s.cmd_g is not None else s.js.get('gripper', 0.0); g1 = math.radians(g_to)
        def step(t):
            if g_to is not None: s.cmd_g = g0 + (g1 - g0) * (t / sec if sec > 0 else 1.0)
            tau = min(t / sec, 1.0) if sec > 0 else 1.0
            tau = tau * tau * (3 - 2 * tau)            # 動き始めと終わりをなめらかにする(急に動き出すと、持ったコマが手の中で回った。2026-11-20)
            u = tau * n; i = min(int(u), n - 1); f = u - i
            s.cmd_q = pts[i] + (pts[i + 1] - pts[i]) * min(f, 1.0)
        s._ticks(sec, step); s.cmd_q = pts[-1]; s._ticks(0.1, lambda t: None); s.settle(qs[-1])
        err = np.degrees(np.abs(s.q() - np.asarray(qs[-1]) - s.pf_cur()))
        if err.max() > 2.0:                  # 腕が指令に届いていない(何かに当たっている)
            s.stuck.append((s.tag, round(float(err.max()), 1), K.ARM[int(err.argmax())]))
            print(f'    [注意] {s.tag}: 腕が指令に届いていない(最大 {err.max():.1f}°、{K.ARM[int(err.argmax())]})', flush=True)
    def hand(s, deg, sec=1.0):
        """ハンドを deg[度] へ、sec 秒かけて(20 Hz で 1点ずつ送る)。腕はそのまま"""
        if s.cmd_q is None: s.cmd_q = s.q()
        g0 = s.cmd_g if s.cmd_g is not None else s.js.get('gripper', 0.0); g1 = math.radians(deg)
        def step(t): s.cmd_g = g0 + (g1 - g0) * (t / sec if sec > 0 else 1.0)
        s._ticks(sec, step); s._ticks(0.3, lambda t: None)
    def hold(s, sec):
        """今の指令を送り続けて待つ"""
        if s.cmd_q is None: s.cmd_q = s.q()
        s._ticks(sec, lambda t: None)
    def q(s): return np.array([s.js.get(n, 0.0) for n in K.ARM])

def hand_q(th, target, pt, seed):
    """コマの点 pt(gripper_link の座標)を、世界の target に置き、ハンドを、角度 th[度] の向きの外向き・水平から PITCH 下向きにする"""
    a = math.radians(th)
    pit = PITCH + _VAR[0]
    zx = np.array([-math.cos(pit) * math.cos(a), -math.cos(pit) * math.sin(a), math.sin(pit)])
    xx = SIDE * np.array([-math.sin(a), math.cos(a), 0.0])
    if _VAR[1]: xx = math.cos(_VAR[1]) * xx + math.sin(_VAR[1]) * np.cross(zx, xx)
    seeds = [seed] if seed is not None else []
    ap = PAN_SIGN * a
    seeds += [[ap, 0.68, 0.95, -1.43, 1.57 * SIDE], [ap, 0.2, 0.9, -1.0, 1.57 * SIDE], [ap, 0.0, 0.3, -0.2, 1.57 * SIDE]]
    best = None
    def _all():                          # 格子の候補は、前の候補で合わなかったときだけ作る(順番は今までと同じ。毎回作ると 1回 0.1 秒かかり、その間 腕が止まっていた。2026-11-27)
        yield from seeds
        yield from grid_seeds(th, target, pt)
    for sd in _all():
        # 位置を先に合わせ、指の向き(z 軸)を次に、閉じる向き(x 軸)は弱く合わせる(手首の回る軸が 2.8° 傾いているので、全部は合わない)
        q, e, ez, ex = K.ik(np.asarray(target, float), pt, zx, xx, sd, w_ori=0.05, w_x=0.02, iters=400)
        if e < 1e-3 and ez < 5 and ex < 8: return q
        if best is None or e + 0.001 * ez < best[0]: best = (e + 0.001 * ez, e, ez, ex, q)
    rng = np.random.default_rng(0)
    for _ in range(12):                  # いちばん近かった解のまわりから、やり直す
        sd = np.asarray(best[4]) + rng.normal(0, 0.3, 5)
        q, e, ez, ex = K.ik(np.asarray(target, float), pt, zx, xx, sd, w_ori=0.05, w_x=0.02, iters=400)
        if e < 1e-3 and ez < 5 and ex < 8: return q
        if e + 0.001 * ez < best[0]: best = (e + 0.001 * ez, e, ez, ex, q)
    raise RuntimeError(f'腕の計算が合わない(角度 {th}°、目標 {np.round(np.asarray(target) * 1000, 1)} mm。いちばん近い: 位置 {best[1] * 1000:.1f} mm、向き {best[2]:.1f}° / {best[3]:.1f}°)')
_GRID = None
def grid_seeds(th, target, pt):
    """関節 2〜4 の格子(土台を回さない面)で、点と傾きがいちばん近い姿勢を探し、土台の角度を合わせて返す"""
    global _GRID
    if _GRID is None:
        lo = [K.LIM[n][0] for n in K.ARM]; hi = [K.LIM[n][1] for n in K.ARM]; g = []
        for b1 in np.linspace(lo[1], hi[1], 24):
            for b2 in np.linspace(lo[2], hi[2], 24):
                for b3 in np.linspace(lo[3], hi[3], 24):
                    T = K.fk([0, b1, b2, b3, 1.57 * SIDE]); f = -T[:3, 2]
                    g.append((b1, b2, b3, T[:3, :3], T[:3, 3], math.atan2(-f[2], f[0])))
        _GRID = g
    a = math.radians(th); r = math.hypot(target[0] - PAN_XY[0], target[1] - PAN_XY[1]); c = []
    for b1, b2, b3, R, p0, pit in _GRID:
        p = R @ pt + p0; d = math.hypot(p[0] - PAN_XY[0] - r, p[2] - target[2]) + 0.05 * abs(pit - PITCH) + abs(p[1]) * 0.5
        c.append((d, [PAN_SIGN * a, b1, b2, b3, 1.57 * SIDE]))
    c.sort(key=lambda v: v[0]); return [v[1] for v in c[:4]]

def vline(th, xy, z0, z1, pt, seed, step=0.01):
    """真上・真下へ動く点の並び(z0 → z1)"""
    n = max(1, int(round(abs(z1 - z0) / step))); out = []
    for i in range(1, n + 1):
        z = z0 + (z1 - z0) * i / n; q = hand_q(th, [xy[0], xy[1], z], pt, seed)
        jump = np.degrees(np.abs(q - np.asarray(seed))).max()
        if jump > 10: raise RuntimeError(f'腕の計算の解が飛んだ(高さ {z * 1000:.0f} mm で {jump:.0f}°)')
        seed = q; out.append(q)
    return out

def pick(arm, rod, level, d, dr=0.0, dt=0.0, name=None):
    """棒 rod の level 段目のコマをつかんで、運ぶ高さへ上げる。dr、dt: つかみに行くハンドを、半径方向・接線方向へずらす量[m]。
    返り値: (閉じたあとの、gripper_link の座標でのコマの底の中心, 持ち上げたあとの同じ値, ハンドの角度[度]) または例外"""
    th = ANG[rod]; a = math.radians(th); x, y = rod_xy(rod)
    if name is not None:                 # コマの位置(測った値)を狙う。棒の中心とは、穴のすき間のぶん(最大 7 mm)違う
        x, y = poses()[name][0][:2]
    fix = PICK_FIX > 0 and name is not None and d < 0.041 and _rnd.random() < PICK_FIX_P   # 45 mm のコマは、ずらすと 4回中 1回落ちたので除く(logs/dbg_pickfix_ring_l.log)
    if fix:                              # 円の中に一様にずらす
        rr, aa = PICK_FIX * math.sqrt(_rnd.random()), _rnd.uniform(0, 2 * math.pi); fr, ft = rr * math.cos(aa), rr * math.sin(aa); dr += fr; dt += ft
    xy = (x + dr * math.cos(a) - dt * math.sin(a), y + dr * math.sin(a) + dt * math.cos(a))
    pt = grasp_point(d); zg = BASE_T + level * H + ZG
    q0 = hand_q(th, [xy[0], xy[1], Z_CARRY], pt, None)
    arm.tag = f'{rod} の上へ'; arm.rot_sec = PICK_ROT[0] if PICK_ROT[1] <= PICK_ROT[0] else _rnd.uniform(*PICK_ROT)
    q_now = arm.cmd_q if arm.cmd_q is not None else arm.q(); pts = [q0]
    if PICK_SPEED > 0: arm.rot_sec = max(1.0, abs(math.degrees(q0[0] - q_now[0])) / PICK_SPEED)
    if getattr(arm, 'at_home', False):   # たたんだ姿勢から: 土台の上の高い所を通る
        pts = [[float(q0[0])] + VIA_Q, q0]; arm.rot_sec = max(arm.rot_sec, HOME_SEC); arm.at_home = False
        if VIA_UP > 0:
            qh = hand_q(th, [xy[0], xy[1], Z_CARRY + VIA_UP], pt, q0)
            pts = [pts[0], qh, q0]
    if OPEN_WITH_PATH: arm.path(pts, arm.rot_sec, g_to=OPEN)
    else: arm.hand(OPEN); arm.path(pts, arm.rot_sec)
    arm.pause_sec = PICK_PAUSE[0] if PICK_PAUSE[1] <= PICK_PAUSE[0] else _rnd.uniform(*PICK_PAUSE)
    if arm.pause_sec > 0: arm.tag = f'{rod} の上で待つ'; arm.hold(arm.pause_sec)
    down = vline(th, xy, Z_CARRY, zg, pt, q0)
    arm.tag = f'{rod} で下ろす(つかむ)'; arm.path(down, 0.25 * len(down))
    arm.pick_fix = None
    if fix:                              # ずらして下ろした所から、測り直したコマの中心へ横に寄せる(1 秒)。持ち上げは中心から真上へ
        cx, cy = poses()[name][0][:2]; qs = []; seed = down[-1]
        for i in range(1, 6):
            u = i / 5; seed = hand_q(th, [xy[0] + (cx - xy[0]) * u, xy[1] + (cy - xy[1]) * u, zg], pt, seed); qs.append(seed)
        arm.tag = f'{rod} でコマの中心へ寄せる'; arm.path(qs, 1.0); arm.wait(0.2)
        arm.pick_fix = (round(fr * 1000, 1), round(ft * 1000, 1))
        q0c = hand_q(th, [cx, cy, Z_CARRY], pt, None); down = vline(th, (cx, cy), Z_CARRY, zg, pt, q0c)
        jump = np.degrees(np.abs(np.asarray(down[-1]) - np.asarray(qs[-1]))).max()
        if jump > 5: raise RuntimeError(f'寄せたあとの姿勢と、真上へ上げる線が合わない({jump:.1f}°)')
    if PRESHIFT_S > 0 and d <= 0.036:    # 小: 固定の指をコマへ寄せる(閉じる間にコマを滑らせない)。持ち上げは寄せた所から真上へ
        cur = (cx, cy) if fix else xy; ex = K.fk(down[-1])[:3, 0].copy(); ex[2] = 0.0; ex /= np.linalg.norm(ex)
        nx, ny = cur[0] + PRESHIFT_S * ex[0], cur[1] + PRESHIFT_S * ex[1]; qs = []; seed = down[-1]
        for i in range(1, 6):
            u = i / 5; seed = hand_q(th, [cur[0] + (nx - cur[0]) * u, cur[1] + (ny - cur[1]) * u, zg], pt, seed); qs.append(seed)
        arm.tag = f'{rod} で固定の指をコマへ寄せる'; arm.path(qs, 0.5); arm.wait(0.2)
        q0s = hand_q(th, [nx, ny, Z_CARRY], pt, None); down = vline(th, (nx, ny), Z_CARRY, zg, pt, q0s)
        jump = np.degrees(np.abs(np.asarray(down[-1]) - np.asarray(qs[-1]))).max()
        if jump > 5: raise RuntimeError(f'寄せたあとの姿勢と、真上へ上げる線が合わない({jump:.1f}°)')
    arm.hand(CLOSE, 1.0); arm.wait(GRIP_WAIT)
    g = math.degrees(arm.js.get('gripper', 0.0))
    return pt, down, g

def in_hand(arm, name):
    T = K.fk(arm.q()); P = poses()[name]
    return T[:3, :3].T @ (P[0] - T[:3, 3]), T[:3, :3].T @ P[1]

def draw_var():
    if not any(CARRY_VAR): return None
    return (_rnd.uniform(-1, 1) * CARRY_VAR[0] / 1000, math.radians(_rnd.uniform(-1, 1) * CARRY_VAR[1]), math.radians(_rnd.uniform(-1, 1) * CARRY_VAR[2]))
def carry_q(th, target, pt, seed, var):
    """運ぶ姿勢を var(高さ[m]、下向きの角度[rad]、手首の回り[rad])だけ変えた hand_q"""
    _VAR[0], _VAR[1] = var[1], var[2]
    try: return hand_q(th, [target[0], target[1], target[2] + var[0]], pt, seed)
    finally: _VAR[0] = _VAR[1] = 0.0

def lift(arm, rod, d, down, pt):
    th = ANG[rod]; up = down[::-1] + [hand_q(th, [*rod_xy(rod), Z_CARRY], pt, down[0])]
    arm.tag = f'{rod} で持ち上げる'; arm.path(up, LIFT_DT * len(up))
    arm.carry_var = draw_var()
    arm.carry_info = None if arm.carry_var is None else (round(arm.carry_var[0] * 1000, 1), round(math.degrees(arm.carry_var[1]), 1), round(math.degrees(arm.carry_var[2]), 1))
    if arm.carry_var:
        arm.tag = f'{rod} の上で運ぶ姿勢を変える'; arm.path([carry_q(th, [*rod_xy(rod), Z_CARRY], pt, up[-1], arm.carry_var)], 1.0)

def place(arm, rod, level, rel, name=None):
    """測ったコマの底の中心 rel(gripper_link の座標)を、棒 rod の level 段目(底の高さ level*H + 3 mm)へ下ろして放し、運ぶ高さへ戻る"""
    zr = PLACE_Z.get(name, 0.003); th = ANG[rod]; x, y = rod_xy(rod); zb = BASE_T + level * H + zr; zc = Z_CARRY - ZG        # 運ぶ高さでのコマの底
    var = getattr(arm, 'carry_var', None); arm.carry_var = None
    aim = (lambda r_: np.array([REL_REST[name][0], r_[1], REL_REST[name][1]])) if name in REL_REST else (lambda r_: r_)   # 狙う点(REL_REST が無ければ測った位置そのまま)
    if name in PLACE_OFS: aim = (lambda f_, o_: (lambda r_: f_(r_) + np.array([o_[0], 0.0, o_[1]])))(aim, PLACE_OFS[name])   # PLACE_OFS の分を足す
    hq = (lambda p_, s_: carry_q(th, [x, y, zc], p_, s_, var)) if var else (lambda p_, s_: hand_q(th, [x, y, zc], p_, s_))
    q0 = hq(aim(rel), arm.q())
    arm.tag = f'{rod} の上へ運ぶ'; q_now = arm.cmd_q if arm.cmd_q is not None else arm.q()
    arm.path([q0], max(2.5, abs(math.degrees(q0[0] - q_now[0])) / CARRY_SPEED) if CARRY_SPEED > 0 else CARRY_SEC)
    if name is not None:                 # 運ぶ間にコマがハンドの中でずれるので、下ろす前に測り直す(2回)
        for _ in range(CARRY_FIX_N):
            arm.wait(0.3); rel, _ax = in_hand(arm, name)
            q0 = hq(aim(rel), arm.q()); arm.tag = f'{rod} の上で合わせる'; arm.path([q0], 1.0)
    if var:                              # 変えた姿勢を、下ろす前に元へ戻す
        if name is not None: rel, _ax = in_hand(arm, name)
        q0 = hand_q(th, [x, y, zc], aim(rel), arm.q()); arm.tag = f'{rod} の上で姿勢を戻す'; arm.path([q0], 1.0)
    # 20 mm ずつ下ろし、そのたびにハンドの中のコマの位置を測り直す(37 mm のコマは、下ろす間に手の中で動くことがある)。
    # コマの底が置く面に着いたら、そこで止める
    track = []
    Rh = []                              # TRACE_DIR=1 のとき、放す前の gripper_link の向き(PLACE_OFS と同じ x・z で、ずれの向きを残す)
    def where(t):
        if name is not None:
            p, ax_ = poses()[name]; track.append(f'{t} 棒から {math.hypot(p[0] - x, p[1] - y) * 1000:.1f} mm・底 {(p[2] - zb + zr) * 1000:+.1f} mm・傾き {math.degrees(math.acos(min(1.0, abs(ax_[2])))):.1f}°')
            if TRACE_DIR:
                if t == '放す前' or not Rh: Rh[:] = [K.fk(arm.q())[:3, :3]]
                d = Rh[0].T @ np.array([p[0] - x, p[1] - y, 0.0]) * 1000; track[-1] += f'・手x {d[0]:+.1f}・手z {d[2]:+.1f}'
    where('下ろす前')                    # 手の中のコマの傾きも残す(2026-11-26。傾いたまま下ろすと棒に引っ掛かる手があった)
    arm.tag = f'{rod} で下ろす(置く)'; z = zc; down = []
    while z > zb + 1e-4:
        zn = max(zb, z - DESC_STEP)
        if name is not None:
            rel, _ax = in_hand(arm, name)
            if poses()[name][0][2] <= zb - zr + 0.001: break          # もう着いている
        seg = vline(th, (x, y), z, zn, aim(rel), arm.cmd_q)          # 指令の続きから(実際の角度は遅れることがある)
        arm.path(seg, 0.3 * len(seg)); down += seg; z = zn
    arm.hold(0.3)
    if not down: down = [arm.q()]
    if PLACE_CLEAR > 0 and name is not None: rel, _ax = in_hand(arm, name)   # 開く前に、手の中のコマの位置を測り直す(開いたあとは、これでコマの位置を見積もる)
    where('放す前')
    if SLIDE_OPEN and name is not None:  # 確かめ用: 開く 1.0 秒と横へ離す 1.0 秒を同時に行い、待たずに上げる(モデルが段を重ねた形)。離す向きと量の決め方は下と同じ
        arm.cmd_q = arm.q() - arm.pf_cur(); T = K.fk(arm.cmd_q); c = T[:3, :3] @ rel + T[:3, 3]; zs = np.linspace(-0.041, -0.101, 61)
        fps = [T[:3, :3] @ np.array([face_x(z_), 0.0, z_]) + T[:3, 3] for z_ in zs]; ds = [float(np.linalg.norm(p_[:2] - c[:2])) for p_ in fps]; j = int(np.argmin(ds))
        hz = T[:3, 2].copy(); hz[2] = 0; hz /= np.linalg.norm(hz); thh = math.degrees(math.atan2(-hz[1], -hz[0])); p_open = poses()[name][0]
        need = RINGS[name] / 2 + PLACE_CLEAR - ds[j] if PLACE_CLEAR > 0 and not SLIDE_PAN else 0.0; qs = [arm.cmd_q]
        if SLIDE_PAN:                    # 土台だけを回す。手の向きも同じだけ回る。上げる線は、回したあとの手の中のコマの位置から
            qn = np.array(arm.cmd_q, float); qn[0] += math.radians(SLIDE_PAN); qs = [qn]; Tn = K.fk(qn)
            c = Tn[:3, :3] @ rel + Tn[:3, 3]; hz = Tn[:3, 2].copy(); hz[2] = 0; hz /= np.linalg.norm(hz); thh = math.degrees(math.atan2(-hz[1], -hz[0]))
        if need > 0:
            u = np.array([*(fps[j][:2] - c[:2]), 0.0]) / ds[j]; qs = []; seed = arm.cmd_q
            ang = lambda p_: math.degrees(math.atan2(p_[1] - PAN_XY[1], p_[0] - PAN_XY[0])); d0 = thh - ang(c)
            for i in range(1, 6):
                p_ = c + u * need * i / 5; seed = hand_q(ang(p_) + d0, list(p_), rel, seed); qs.append(seed)
            c = c + u * need; thh = ang(c) + d0
        arm.tag = f'{rod} で開きながら離す'; arm.path(qs, 1.0, g_to=OPEN)
        arm.clear_mv = float(np.linalg.norm(poses()[name][0][:2] - p_open[:2])) * 1000; where('離したあと')
        arm.tag = f'{rod} で上げる(置いたあと)'; up = vline(thh, (c[0], c[1]), c[2], zc, rel, arm.cmd_q); arm.path(up + [q0], 0.25 * len(up) + 0.5)
        where('上げたあと'); arm.place_track = track
        return
    if OPEN_MID: arm.hand(OPEN_MID[0], OPEN_SEC); arm.hold(OPEN_MID[1])
    arm.hand(OPEN, OPEN_SEC); arm.hold(PLACE_HOLD); where('開いたあと')
    arm.tag = f'{rod} で上げる(置いたあと)'
    if PLACE_CLEAR > 0 and name is not None:
        arm.cmd_q = arm.q() - arm.pf_cur(); T = K.fk(arm.cmd_q)          # 開く間に腕は指令どおりに動かない(固定の指が溝の中に残って押し付け続ける)ので、実際の角度から考える
        c = T[:3, :3] @ rel + T[:3, 3]; zs = np.linspace(-0.041, -0.101, 61)           # c: コマの底の中心(開く前の手の中の位置から)。zs: 固定の指の深さ(全長)
        fps = [T[:3, :3] @ np.array([face_x(z_), 0.0, z_]) + T[:3, 3] for z_ in zs]; ds = [float(np.linalg.norm(p_[:2] - c[:2])) for p_ in fps]; j = int(np.argmin(ds))
        need = RINGS[name] / 2 + PLACE_CLEAR - ds[j]; hz = T[:3, 2].copy(); hz[2] = 0; hz /= np.linalg.norm(hz); thh = math.degrees(math.atan2(-hz[1], -hz[0]))
        p_open = poses()[name][0]
        if CLEAR_BACK.get(name, 0) > 0:      # 先に手を手のひら側へ下げる(手のひら・動く指の付け根をコマから離す)。手の向きは土台に合わせる
            bk = T[:3, 2].copy(); bk[2] = 0; bk /= np.linalg.norm(bk); qs = []; seed = arm.cmd_q
            ang = lambda p_: math.degrees(math.atan2(p_[1] - PAN_XY[1], p_[0] - PAN_XY[0])); d0 = thh - ang(c)
            for i in range(1, 6):
                p_ = c + bk * CLEAR_BACK[name] * i / 5; seed = hand_q(ang(p_) + d0, list(p_), rel, seed); qs.append(seed)
            arm.path(qs, 0.5); c = c + bk * CLEAR_BACK[name]; thh = ang(c) + d0
            arm.cmd_q = arm.q() - arm.pf_cur(); T = K.fk(arm.cmd_q)
        if need > 0:
            u = np.array([*(fps[j][:2] - c[:2]), 0.0]) / ds[j]; qs = []; seed = arm.cmd_q
            # 5 軸の腕では、手の水平の向きは土台の角度でほぼ決まる。横へ動くぶん土台が回るので、手の向きも同じだけ回す
            # (2026-11-27 まで thh を固定していて、30 mm 以上で腕の計算が合わなかった。CLEAR_YAW=0 で元の固定に戻せる)
            ang = lambda p_: math.degrees(math.atan2(p_[1] - PAN_XY[1], p_[0] - PAN_XY[0])); d0 = thh - ang(c)
            for i in range(1, 6):
                p_ = c + u * need * i / 5; th_i = ang(p_) + d0 if CLEAR_YAW else thh
                seed = hand_q(th_i, list(p_), rel, seed); qs.append(seed)
            arm.path(qs, 1.0); c = c + u * need
            if CLEAR_YAW: thh = ang(c) + d0
        arm.clear_mv = float(np.linalg.norm(poses()[name][0][:2] - p_open[:2])) * 1000   # 離す間にコマが動いた量(xy の位置の差)[mm]
        where('離したあと'); up = vline(thh, (c[0], c[1]), c[2], zc, rel, arm.cmd_q); arm.path(up + [q0], 0.25 * len(up) + 0.5)
    else: arm.path(down[::-1][1:] + [q0], 0.25 * len(down))
    where('上げたあと')
    arm.place_track = track
