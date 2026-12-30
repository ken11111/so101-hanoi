#!/usr/bin/env python3
"""腕の制御サーバー。腕に指令を出すのは、このプログラムだけ。起動したときは模擬の腕(mock)で、実機には画面の操作でつなぐ。説明は docs/設計.md
  python server/server.py [--kit <フォルダ>] [--port 8901]
  GET /v1/status /v1/models   POST /v1/torque /v1/target /v1/release /v1/stop /v1/hand/open /v1/clear /v1/slow /v1/model/prepare・start・abort・result /v1/detections /v1/mock /v1/arm/connect /v1/compare /v1/homing/start・middle・finish・cancel・zero  /v1/pose(姿勢へ移動、T24)・/v1/calib/pan_zero(土台の零点を local.toml へ保存、T24)   GET /v1/ports"""
import argparse, csv, hmac, json, math, os, re, urllib.parse, shutil, subprocess, sys, threading, time, tomllib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from safety import Safety, Assist, Config, JOINTS
from mock_arm import MockArm
from model import Runner, GUI_LOST
from arm_sts import NoArm, StsArm, open_real, ports
from homing import Homing, set_zero
import lift, pose as PZ, updater as UP, types, cam_check as CC
R_PAN = 0.28        # 横のずらし[mm]を土台の角度に直すときの半径[m]。棒は回る軸(PAN_X)から 0.28 m(detector/geom.py の R、infer.py の R_TRAIN)。横の mm は「棒の所の mm」。横 + = 土台の角度が増える = 腕から見て右(2026-12-14 T16。前は 0.24 で、棒の所で 1.17 倍効いていた)
def toml(path):
    """設定ファイルを読む。メモ帳の「UTF-8 (BOM 付き)」でも読めるように、先頭の BOM を外す。読めなければ、ファイル名つきで ValueError"""
    try:
        with open(path, encoding='utf-8-sig') as f: return tomllib.loads(f.read())
    except tomllib.TOMLDecodeError as e: raise ValueError(f'{os.path.basename(path)} が読めない: {e}')
MM_PER_DEG = R_PAN * math.pi / 180 * 1000      # 土台 1° が棒の所(回る軸から R_PAN)で動かす横の距離[mm]。約 4.89
PAN_ZERO_MAX = 5.0
PAN_ZERO_RATE = 0.5      # (T28)トルクが入っているとき、零点を新しい値へ近づける速さの上限[度/秒]。棒の所で約 2.4 mm/秒
PAN_ZERO_DT_MAX = 0.1      # 1 回の近づけで進める時間の上限[秒](周期が止まったあとに跳ばない)
def pan_zero_proposal(diff_mm):
    """(T24)土台の零点の補正の案[度]。diff_mm = 写真で読んだ「実物の指先と棒の横の差」−「モデルの差」(腕から見て右が +)。実物が右へずれているなら、実際の土台の角度を左(−)へ戻す。案 = −差 ÷ MM_PER_DEG"""
    return -float(diff_mm) / MM_PER_DEG
def pan_zero_value(v, where='pan_zero_deg'):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > PAN_ZERO_MAX: raise ValueError(f'{where} がおかしい(−{PAN_ZERO_MAX:g}〜{PAN_ZERO_MAX:g}°の数)')
    return float(v)
def save_pan_zero(kit, v):
    """(T24)config/local.toml の [calib] pan_zero_deg を書く(T25: 書き方は updater.set_local と同じ)。書く前に local.toml.bak_日時 へ写しを取る。ほかの行・コメントは変えない。書いたあと読み直して確かめ、違えば写しから戻す。バックアップの名前を返す(local.toml が無ければ None)"""
    try: return UP.set_local(kit, {'calib.pan_zero_deg': round(float(v), 3)}, toml)
    except UP.UpdateError as e: raise ValueError(str(e))
def check_safety_place(c):
    if not (0 <= c.place_load_pct <= 100 and 0 <= c.place_follow_deg <= 20 and 0 <= c.place_backoff_mm <= 40): raise ValueError('common.toml の place_load_pct(0〜100)・place_follow_deg(0〜20)・place_backoff_mm(0〜40)がおかしい')
def check_place_basic(pl):
    """z_lift_mm(0〜20)と shift_mm(ring_s・ring_m・ring_l、−30〜30)。返す: (z_lift_mm, shift の辞書)"""
    z = float(pl.get('z_lift_mm', 0.0))
    if not 0 <= z <= 20: raise ValueError('z_lift_mm がおかしい(0〜20)')
    sh = {k: float(v) for k, v in dict(pl.get('shift_mm', {})).items()}
    if any(k not in ('ring_s', 'ring_m', 'ring_l') or not -30 <= v <= 30 for k, v in sh.items()): raise ValueError('shift_mm がおかしい(ring_s・ring_m・ring_l、−30〜30)')
    return z, sh
def validate_local(local):
    """(T25)local.toml の中身(節 → 辞書)を、サーバーが起動で読むときと同じ検査にかける(上の check_* と place_cfg、pan_zero_value を使う)。だめなら ValueError"""
    try:
        c = Config()
        for k, v in dict(local.get('safety', {})).items():
            if k in ('place_load_pct', 'place_follow_deg', 'place_backoff_mm'): setattr(c, k, float(v))
        check_safety_place(c); pl = dict(local.get('place', {})); check_place_basic(pl); Controller.place_cfg(types.SimpleNamespace(), pl)
        if 'calib' in local and 'pan_zero_deg' in dict(local['calib']): pan_zero_value(dict(local['calib'])['pan_zero_deg'])
    except (TypeError, AttributeError) as e: raise ValueError(f'値の形がおかしい: {e}')
POSE_GATE_TOL, POSE_GATE_WAIT = 1.0, 3.0      # 下ろす段に入る前に、土台が目標から 1° 以内になるまで待つ。待ちの上限[秒](T24c R2)
SR_WAIT = 0.5      # (T67)探しの下ろしで、指令が下りきってから実際が下りるのを待つ秒
TOP_B_WIN = 3.0      # (T108)4 手目の始めから、棒の全長の傾きを測る画像の秒
CAM_SEL, CAM_WAIT = 2.6, 3.0      # (T84)カメラの確かめ: 手の終わりから、画像を選んで頼む秒・結果を待つ上限の秒(過ぎたら「判定できない」で進む。方策の時計は 'cam' で、その間止める)
HV_WAIT, HV_MEAS, HV_SETTLE, HV_MAX_S = 0.7, 0.8, 0.3, 8.0      # (T89)待つ間の補正: 置く間に入ってから測り始めるまで・測る秒・ずらしたあと落ち着かせる秒・全体の上限[秒]
HV_BUSY = ('m1', 'shift', 'settle', 'm2')
HV_STEP_MM, HV_STEP_PAUSE = 3.0, 0.4      # (T110)待つ間のずらしは、奥行き・横とも 1 段 3 mm まで、段の間に 0.4 秒止める。続けて 5.6 mm 動かすと肩の指令 − 実際が −2.6° になり「置く間の当たり」で止まった(192046 の 7 手目 8.8 mm・4 手目 6.1 mm)。3 mm の段(試し A)・4.9 mm までは止まっていない
HV_TOP_GAIN = 0.75      # (T109)設定に係数が無い手を画面で足すときの係数
HV_TOP_DEAD = 0.5      # (T109)上の口のずれが目標をこれ[mm]以下しか越えないなら寄せない(待つ間の揺れ 中央 0.2 mm)
PB_BUSY, PB_SETTLE, PB_MAX_S = ('move', 'hold', 'back'), 0.3, 40.0      # (T100)試し A: 方策の時計を止める段・各段で止まってから値を使い始めるまで[秒]・全体の上限[秒]
GO_DELAY, GO_WAIT, GO_SUM_MAX = 0.4, 3.0, 12.0      # (T100)試し B: 手先が 150 mm を越えてから測りを頼むまで[秒](画像のファイルが書かれるのを待つ)・結果を待つ上限[秒]・待つ間の奥行きの補正と足した寄せの上限[mm]
HV_DEP_GAIN_ABS = 0.96      # (T94)右の台座で、遠い向き dr + 1 mm あたりの奥行き dep の減り(幾何 T85: 画像の奥行きの向きと棒の外向きの内積 −0.96)。dr = (dep − 基準)/0.96
RR_DZ_STEP = 4.0      # (T88)下ろし直しの上げ下げ: 1 周期に動かす高さの上限[mm](関節の速さの上限 release_retry_joint_rate_deg_s が先に効く)
RR_BUSY = ('up', 'look', 'move', 'lower', 'check')      # (T82)下ろし直しの段のうち、方策の時計を止め、ハンドの指令を gc0 より開かせない間
RR_SLOW, RR_MAX_S, RR_STILL, RR_UP_LIM, RR_UP_MAX, RR_UP_FRAC, RR_UP_MOVE = 8.0, 60.0, 0.4, 65.0, 5.0, 0.6, 0.5
RR_UP_NEAR, RR_UP_MARGIN, RR_LOOK_SETTLE, RR_LOOK_S, RR_CAM_MAX, RR_E_MIN, RR_E_AGE, RR_E_N = 10.0, 5.0, 0.3, 0.8, 12.0, 2.0, 0.3, 3      # (T85)up: 止まったとき実際が z_enter からこの量[mm]以内なら進む・zu に足す余裕[mm] / look: 落ち着かせる秒・見る秒の合計(落ち着かせたあとの 0.5 秒の値を使う)/ 画像からのずらしの上限[mm]・使う e の下限[mm]・画像の古さの上限[秒]・値の数の下限
# (T82b)up: 指令が着いてから待つ上限[秒]・上げる量のこの割合まで実際が上がっていれば進める・実際が止まったとみなす動き[mm]      # (T82)元の高さのこの量[mm]手前から、下ろす速さを search_rate_mm_s に落とす・1 手の合計の上限[秒]・実際の手先が止まったとみなす秒
SR_CMO_MAX, SR_UP_LIM = 40.0, 35.0      # (T86)探しの手を上げる量(cmo の高さ)の上限[mm]・探しの間の up() の上限[度]。170723 の回 3・4 は 33・36 mm で 25° を越えた。(T87)30 → 40 mm: 191424 では再当たりの上げが 12(基準)+ e 12〜15 + lift 5 = 29〜32 mm になり、30 mm で 6 回止まった。40 mm は、探しの姿勢 8 つで up() の関節の変わりが最大 25.4°(中の台座)= SR_UP_LIM 35° の内側(50 mm でも 30.4°)
SR_LOOK_S, SR_LOOK_SETTLE = 0.8, 0.3      # (T86)探しの up のあと、画像の e を見る秒(最初の 0.3 秒は捨てる)
SR_BUSY = ('up', 'look', 'home', 'move', 'lower', 'ret')      # (T69)探しの段のうち、方策の時計を止め、追従の止まりを見ない間
UP_LIM = 25.0      # up(): 高さ・ずらしを足して 1 関節がこれ(度)を越えて変わるなら、計算がおかしいとみて書かない。下ろし直しの間だけ RR_UP_LIM(上げる量が大きいため)
CM_RATE, CM_SETTLE, CM_BACK_SETTLE, CM_TIMEOUT, CM_PAN_ERR, CM_DROP = 0.02, 0.2, 0.1, 1.5, 2.0, 3.0      # pick_close_move(T38): 寄せの速さ[m/秒]・寄せ終わってから閉じ始めるまで[秒]・back のあと[秒]・寄せが終わらないと止める[秒]・土台の追従の上限[度]・方策のハンドの指令が下がったとみなす量[度]
RG_OPEN, RG_OPEN_MAX, RG_RATE, RG_OPEN_TOL, RG_SETTLE, RG_TIMEOUT, RG_RISE, GJ_REL = 15.0, 45.0, 40.0, 3.0, 0.3, 3.0, 0.005, 3.0      # つかみ直し(T62): 開く量[度](今の握りから)・開く上限[度](推論の「放した」= 60° より下)・指の速さ[度/秒]・開いたとみなす差[度]・開いて待つ[秒]・段ごとの上限[秒]・判定前に手が上がってよい量[m]/置く間の握りの変わり: 指令が g0 − 3° より開く側(放し始め)では見ない
POSE_TOL, POSE_WAIT = 3.0, 6.0      # 姿勢へ移動: 着いたとみなす差[度](腕の 5 関節)、終わりまで出したあと待つ秒数
TEL = ['speed', 'load', 'current', 'voltage', 'temp', 'status']
class Controller:
    up_lim = UP_LIM      # up() の上限(度)。下ろし直しの間だけ、インスタンスで RR_UP_LIM にする(T82)
    def __init__(s, arm, kit, hz=50, record=True):
        cfg = toml(os.path.join(kit, 'config', 'common.toml'))
        c = Config(); sc = dict(cfg.get('safety', {})); lf = os.path.join(kit, 'config', 'local.toml')
        if os.path.exists(lf):      # 置く間の当たりの線(2026-12-13)だけは、その PC の local.toml の [safety] で上書きできる
            sc.update({k: v for k, v in toml(lf).get('safety', {}).items() if k in ('place_load_pct', 'place_follow_deg', 'place_backoff_mm')})
        cfg = {**cfg, 'safety': sc}
        for k in ('watchdog', 'follow_err', 'follow_sec', 'place_load_pct', 'place_follow_deg', 'place_backoff_mm'): setattr(c, k, float(sc.get(k, getattr(c, k))))
        check_safety_place(c)
        c.rate = [float(x) for x in sc.get('rate', c.rate)]; c.first_rate = float(sc.get('slow_rate', c.first_rate))
        if len(c.rate) != 6 or not all(0 < x <= 360 for x in c.rate) or not 0 < c.watchdog <= 1: raise ValueError('common.toml の安全の値がおかしい')
        s.assist = Assist(float(sc.get('assist_max', 5.0)))
        if not 0 <= s.assist.limit <= 10: raise ValueError('common.toml の assist_max がおかしい(0〜10)')
        s.start_pose, s.start_tol = cfg['start_pose']['deg'], cfg['start_pose']['tol']
        pl = dict(cfg.get('place', {})); lf = os.path.join(kit, 'config', 'local.toml')
        if os.path.exists(lf):      # 場所ごとの値は、その PC の local.toml で上書きする
            pl.update(toml(lf).get('place', {}))
        s.dz_mm, s.shift = check_place_basic(pl); s.dz = s.dz_mm / 1000; cfg = {**cfg, 'place': {**cfg.get('place', {}), 'z_lift_mm': s.dz_mm}}
        s.dr = 0.0; cfg['place']['shift_mm'] = s.shift      # コマを持つ間、手を土台から遠い向きにずらす[mm]
        s.place_cfg(pl); s.dt = 0.0; s.pl = {}
        s.calib_cfg(cfg, lf); s.update_cfg(lf)
        cfg['calib'] = {**dict(cfg.get('calib', {})), 'pan_zero_deg': s.pan_zero, 'safe_height_mm': round(s.pose_z * 1000, 1)}; s.cfg_calib = cfg['calib']
        s.dpz = 0.0; s.plk = None; s.stage = None; s.cmo = [0.0, 0.0, 0.0]; s.cm = dict(phase='idle', key=None, ref=None, t=None, settle=None); s.cm_rate = CM_RATE; s.rg = s._rg0(None); s.sr = s._sr0(None); s.rr = s._rr0(None); s.up_lim = UP_LIM; s.pgd = None; cfg['place'].update(s._place_meta())
        s.arm, s.kit, s.hz, s.safe, s.lock = arm, kit, hz, Safety(c), threading.RLock(); s.present, s.t_read, s.err, s.run = None, -1e9, '', True; s.tel = {}; s.n = 0; s.det = []; s.homing = Homing(); s.cfg = cfg; s.t_gui = -1e9; s.cmp = dict(phase='idle', message='', file='')
        s.model = Runner(s, kit); s.f = None; s.dir = ''; s.log_err = ''; s.stand_lock = threading.Lock(); s.hv = s._hv0(None); s.pb = s._pb0(None); s.go = s._go0(None); s.go_seq = 0; s.ca = dict(prev=None, job=None, last=None, seq=0, wlog=[], hover=dict(key=None, vals=[]), wt=None); s.cc = CC.CamCheck()
        if s.cam_after != 'off' or s.cam_watch: s.cc.start()      # (T84)画像を読む別の糸
        if record: s._open()
        s.disk = shutil.disk_usage(kit).free; s.update_refresh(); s.th = threading.Thread(target=s._loop, daemon=True); s.th.start()
    def _place_meta(s): return dict(pick_close_move={str(k): dict(v) for k, v in s.pick_close.items()}, pick_lift_mm={str(k): v for k, v in s.pick_lift.items()}, pick_lift_piece_mm=dict(s.pick_lift_piece), grip_range_deg=s.grip_range, hold_above_rod_s=s.hold_s, descend_rate=s.desc_rate, shift_move_mm={str(k): list(v) for k, v in s.shift_move.items()}, pick_shift_move_mm={str(k): list(v) for k, v in s.pick_shift.items()}, regrasp_g_th_deg={str(k): v for k, v in s.regrasp_th.items()}, regrasp_max=s.regrasp_max, regrasp_lift_mm=s.regrasp_lift, regrasp_shift_mm=[list(v) for v in s.regrasp_shift], place_grip_jump_deg=s.grip_jump, search_load_pct=s.search_load, search_lift_mm=s.search_lift, search_hit_s=s.search_hit_s, search_follow_deg=s.search_follow, search_dirs_mm=[list(v) for v in s.search_dirs], search_pan_first=s.search_pan_first, search_rate_mm_s=s.search_rate, search_probe_mm=s.search_probe, search_max_s=s.search_max_s, release_guard=s.release_guard, release_guard_load_pct=s.release_guard_load, release_retry_max=s.release_retry_max, release_retry_dirs_mm=[list(v) for v in s.release_retry_dirs], release_retry_dirs_by_k={str(k): [list(w) for w in v] for k, v in s.release_retry_by_k.items()}, cam_after_check=s.cam_after, cam_watch_log=s.cam_watch, release_retry_cam=s.release_retry_cam, release_retry_cam_sign={str(k): v for k, v in s.release_retry_cam_sign.items()}, search_cam_gain={str(k): list(v) for k, v in s.search_cam_gain.items()}, release_retry_joint_rate_deg_s=s.release_retry_joint_rate, hover_cam=s.hover_cam, hover_cam_line_mm=s.hover_cam_line, hover_cam_by_k={str(k): list(v) for k, v in s.hover_cam_by_k.items()}, hover_cam_dep_by_k={str(k): list(v) for k, v in s.hover_cam_dep_by_k.items()}, hover_top_by_k={str(k): list(v) for k, v in s.hover_top_by_k.items()}, hover_cam_gain={str(k): v for k, v in s.hover_cam_gain.items()}, search_dirs_by_stand_mm={str(k): [list(w) for w in v] for k, v in s.search_dirs_by.items()}, search_cam=s.search_cam, cam_e_base_mm={str(k): v for k, v in s.cam_e_base.items()}, hover_probe=s.hover_probe, hover_probe_k=list(s.probe_k), cam_after_tilt_k=list(s.tilt_k), cam_after_tilt_deg=s.tilt_deg, hover_probe_dr_mm=list(s.probe_dr), hover_probe_hold_s=s.probe_hold, grip_offset_corr=s.grip_corr, grip_offset_k=list(s.grip_k), grip_offset_line_mm=s.grip_line, grip_offset_gain=s.grip_gain, grip_offset_max_mm=s.grip_max, cam_top_k=list(s.top_k))
    @staticmethod
    def _hv0(key): return dict(key=key, phase='idle', t=None, tw=None, b0=0.0, b1=0.0, e=None, delta=None, dt=None, after=None, dep=None, dr=None, dep_after=None, on=False, gdr=None, skip=None, top=None, tdr=None, top_after=None)      # 待つ間の補正の状態(T89)。on = 画像の補正をする手か、gdr = 試し B で足した奥行き(T100)
    @staticmethod
    def _pb0(key): return dict(key=key, phase='idle', i=0, t=None, tw=None, t0=None, b=None, res=[])      # (T100)試し A の状態
    @staticmethod
    def _go0(key): return dict(key=key, phase='idle', t=None, id=None, D=None, why='', ms=None)      # (T100)試し B(つかんだずれ D)の状態
    @staticmethod
    def _rr0(key): return dict(phase='idle', key=key, n=0, i=0, t0=None, b=None, zu=None, ht=None, ta=None, tu=None, zs=None, zst=None, tc=None, m=None, dirs=[], nmax=0, cam=False, sign=0, e_hover=None, dt_tot=0.0, v=(0.0, 0.0), e=None, e_src='', tl=None, tlw=None, live=False, p0=None, dz=0.0, dzm=0.0)      # 置く間の下ろし直しの状態(T82)
    @staticmethod
    def _sr0(key): return dict(phase='idle', key=key, i=0, t=None, t0=None, b=None, order=[], dr=0.0, dt=0.0, zh=None, ht=None, ta=None, e=None, zl=None, rl=0.0, nl=False, cu=False, tl=None, tlw=None, p0=None, dz=0.0, cs=dict(src='', e=None, delta=None, dt=None, dr=None))      # 置く間の探しの状態(T66)。rl = 再当たりの up で、指令が先走った分を上げる量[mm](T86。基準には足さない)。nl = up のあとに画像を見る。cs = 画像のずらし(src・e・Δ・dt)
    @staticmethod
    def _rg0(key): return dict(phase='idle', key=key, n=0, g=None, t=None, z0=None, gc=None, go=None, settle=None, b=None, dr=0.0, dt=0.0)      # つかみ直しの状態(T62)
    def update_cfg(s, lf):
        """(T25)送り込みの鍵(local.toml の [update] key。32 文字以上)。無ければ、受け取る口は閉じたまま。鍵は記録・ログ・状態に出さない"""
        u = dict(toml(lf).get('update', {})) if os.path.exists(lf) else {}; k = u.get('key', '')
        if k and (not isinstance(k, str) or len(k) < 32 or len(set(k)) < 12): raise ValueError('local.toml の [update] key は 32 文字以上で、12 種類以上の文字を含む(tools/send_update.py --make-key で作る)')
        s.update_key = k or ''; s.upd_restart = []; s.upd_lock = threading.Lock(); s.upd_cache = None; s.built = ''; s.upd_msg = ''
    def update_refresh(s):
        """状態に出す「置いてある包み・入れた包み」の表を作り直す(ファイルを読むので、起動・受け取り・入れる・戻す・捨てるときだけ)"""
        pend = []
        for x in UP.list_dir(s.kit, 'pending'):
            try: pend.append(dict(id=x['id'], **UP.summary(s.kit, x['summary'], toml)))
            except Exception as e: pend.append(dict(id=x['id'], kind='?', note=f'読めない: {e}'))
        for p in pend: p['note'] = p.get('note') or ''
        app = [dict(id=x['id'], kind=x['kind'] or '', can_reapply=bool(x['summary'].get('undone')) and os.path.isfile(UP._dir(s.kit, 'applied', x['id'], 'package.zip')), at=x['summary'].get('at') or '', undone=x['summary'].get('undone') or '', diff=x['summary'].get('diff') or [], to=x['summary'].get('to') or '', files=len(x['summary'].get('files') or []), staged=x['summary'].get('staged') or [])      # 画面が文字列として読む欄は、null にしない(T26)
                for x in UP.list_dir(s.kit, 'applied')][-UP.KEEP_APPLIED:]
        s.built = UP.read_built(s.kit); s.upd_cache = dict(open=bool(s.update_key), pending=pend, applied=app, restart=list(s.upd_restart), msg=s.upd_msg, max_mb=UP.MAX_BYTES // 1048576)
    def validate_sets(s, sets):
        """設定の包みの値を、今の local.toml に重ねて、起動で読むときと同じ検査にかける。許すキー以外は断る"""
        lf = os.path.join(s.kit, 'config', 'local.toml'); cur = toml(lf) if os.path.exists(lf) else {}; m = {sec: dict(v) for sec, v in cur.items() if isinstance(v, dict)}
        for k, v in sets.items():
            if k not in UP.CONFIG_KEYS: raise UP.UpdateError(400, f'許していないキー: {k}')
            sec, kk = k.split('.', 1); m.setdefault(sec, {})[kk] = v
        try: validate_local(m)
        except ValueError as e: raise UP.UpdateError(400, f'値が範囲の外か、形が違う: {e}')
    def update_upload(s, hdr, body, ip):
        """(T25)POST /v1/update/upload。署名・時刻・番号・大きさ・中身を確かめ、通ったら置いておく(入れない)。だめなら UpdateError(番号, 理由)"""
        with s.upd_lock:
            try:
                UP.verify_request(s.update_key, hdr.get('X-So101-Ts'), hdr.get('X-So101-Nonce'), hdr.get('X-So101-Sig'), body, time.time(), os.path.join(s.kit, 'data', 'updates', 'nonces.json'))
                man, files = UP.parse(body)
                if man['kind'] == 'config': s.validate_sets(man['set'])
                else: UP.check_from(man, s.kit)
                uid = UP.store_pending(s.kit, body, man, time.time())
            except UP.UpdateError as e: UP.log(s.kit, '断った', '', f'{ip}: {e}'); raise
            UP.log(s.kit, '受けた', uid, f'{ip} {man["kind"]} {len(body)} バイト {man.get("note", "")}'); s.update_refresh(); return uid
    def update_can_apply(s):
        if s.safe.state == 'MOVING' or s.pose_move is not None or s.model.phase == 'running' or s.homing.phase != 'idle': raise ValueError('動いている間は入れられない(脱力か、止まっているときに)')
    def update_apply(s, d):
        """「入れる」。腕が脱力か止まっているときだけ。入れる前に写しを取る。設定は、読み直せるものを読み直す(零点・z_lift_mm は起動し直しで効く)。プログラムは、起動し直しが要る"""
        uid = d.get('id'); s.update_can_apply()
        with s.upd_lock:
            try:
                pd, man = UP._load(s.kit, 'pending', uid)
                with open(os.path.join(pd, 'package.zip'), 'rb') as f: man, files = UP.parse(f.read())
                if man['kind'] == 'config':
                    s.validate_sets(man['set']); info = UP.apply_config(s.kit, uid, man, toml); msg = s._after_config(man['set'])
                else: info = None; _, staged = UP.apply_code(s.kit, uid, man, files); msg = '制御サーバーと画面を起動し直してください' + (f'(使われていて置き換えられないファイル {len(staged)} 個は、起動し直すときに置き換わります)' if staged else ''); s.upd_restart.append('code')
                shutil.copy2(os.path.join(pd, 'package.zip'), os.path.join(UP._dir(s.kit, 'applied', uid), 'package.zip')); shutil.rmtree(pd)
            except UP.UpdateError as e: UP.log(s.kit, '断った(入れる)', uid or '', e); raise ValueError(str(e))
            except (OSError, KeyError, TypeError) as e: UP.log(s.kit, '失敗(入れる)', uid or '', repr(e)); raise ValueError(f'入れられなかった(元に戻した): {e}')      # 腕は止めない
            UP.log(s.kit, '入れた', uid, f'{man["kind"]} {msg}'); s.upd_msg = msg; UP.prune_applied(s.kit); s.update_refresh()
    def _after_config(s, sets):
        """設定を入れた後: 読み直せる設定は読み直す。起動し直しで効く設定は、そう知らせる"""
        rs = [k for k in sets if k in UP.RESTART_KEYS]
        if 'calib.pan_zero_deg' in sets: s.pan_zero_saved = round(float(sets['calib.pan_zero_deg']), 3)      # T28: 効かせるのは _pan_zero_step(OFF ならすぐ、HOLD ならゆっくり)
        s.upd_restart.extend(k for k in rs if k not in s.upd_restart); s.reload_local()
        return '読み直した' + (f'。起動し直すと効く: {", ".join(rs)}' if rs else '')
    def reload_local(s):
        """(T25)local.toml の place・safety の当たりの値を読み直す(動いていないときだけ呼ぶ)。z_lift_mm は、トルクが入ったまま変えると送る角度がとぶので読み直さない(起動し直しで効く)。零点は _pan_zero_step がゆっくり効かせる(T28)。記録は新しく分ける(meta.json に新しい値が残る。零点は、そのときに効いている値)"""
        cc = toml(os.path.join(s.kit, 'config', 'common.toml')); lf = os.path.join(s.kit, 'config', 'local.toml'); loc = toml(lf) if os.path.exists(lf) else {}
        validate_local(loc); pl = {**dict(cc.get('place', {})), **dict(loc.get('place', {}))}; pl['z_lift_mm'] = s.dz_mm
        sc = {**dict(cc.get('safety', {})), **{k: v for k, v in dict(loc.get('safety', {})).items() if k in ('place_load_pct', 'place_follow_deg', 'place_backoff_mm')}}
        for k in ('place_load_pct', 'place_follow_deg', 'place_backoff_mm'):
            if k in sc: setattr(s.safe.cfg, k, float(sc[k]))
        s.shift = check_place_basic(pl)[1]; s.place_cfg(pl); s.cfg['place']['shift_mm'] = s.shift; s.cfg['place'].update(s._place_meta())
        s.cfg['safety'] = {**s.cfg.get('safety', {}), **{k: getattr(s.safe.cfg, k) for k in ('place_load_pct', 'place_follow_deg', 'place_backoff_mm')}}
        s.cfg['calib']['pan_zero_deg'] = s.pan_zero
        if s.dir: s._open()
    def update_undo(s, d):
        uid = d.get('id'); s.update_can_apply()
        with s.upd_lock:
            try:
                _, info = UP._load(s.kit, 'applied', uid)
                if info.get('kind') == 'config':
                    UP.undo_config(s.kit, uid, toml); lf = os.path.join(s.kit, 'config', 'local.toml'); loc = toml(lf) if os.path.exists(lf) else {}
                    s.pan_zero_saved = float(dict(loc.get('calib', {})).get('pan_zero_deg', 0.0)); s.upd_restart.extend(k for k in (x['key'] for x in info['diff']) if k in UP.RESTART_KEYS and k not in s.upd_restart); s.reload_local(); msg = '元へ戻して、読み直した'
                else: UP.undo_code(s.kit, uid); s.upd_restart.append('code'); msg = 'プログラムを元へ戻した。制御サーバーと画面を起動し直してください'
            except UP.UpdateError as e: UP.log(s.kit, '断った(戻す)', uid or '', e); raise ValueError(str(e))
            except (OSError, KeyError, TypeError) as e: UP.log(s.kit, '失敗(戻す)', uid or '', repr(e)); raise ValueError(f'戻せなかった: {e}')
            UP.log(s.kit, '戻した', uid, msg); s.upd_msg = msg; UP.prune_applied(s.kit); s.update_refresh()
    def update_reapply(s, d):
        """(T33)戻した更新を、もう一度「置く」(pending に戻す)。入れるのは、人が「入れる」を押したときだけ(今までと同じ)。包みの検査(ハッシュ・道・前の版・値の範囲)は、受け取るときと同じ"""
        uid = d.get('id')
        with s.upd_lock:
            try:
                body = UP.reapply_body(s.kit, uid); man, files = UP.parse(body)
                if man['kind'] == 'config': s.validate_sets(man['set'])
                else: UP.check_from(man, s.kit)
                new = UP.store_pending(s.kit, body, man, time.time())
            except UP.UpdateError as e: UP.log(s.kit, '断った(もう一度置く)', uid or '', e); raise ValueError(str(e))
            UP.log(s.kit, 'もう一度置いた', new, f'{man["kind"]} 元の番号 {uid}'); s.upd_msg = '置きました。内容を見て「入れる」を押してください'; s.update_refresh()
    def update_discard(s, d):
        uid = d.get('id')
        with s.upd_lock:
            try: pd, _ = UP._load(s.kit, 'pending', uid)
            except UP.UpdateError as e: raise ValueError(str(e))
            shutil.rmtree(pd); UP.log(s.kit, '捨てた', uid, ''); s.update_refresh()
    def calib_cfg(s, cfg, lf):
        """(T24)較正の設定。common.toml の [calib](poses = 姿勢の表、safe_height_mm = 姿勢へ移動で上げる手先の高さ)と、local.toml の [calib] pan_zero_deg(腕ごと。既定 0、±5° まで。越えたらエラー)
        pan_zero_deg: 実際の土台の角度 = 見かけの角度 + pan_zero_deg。反映(T28): 脱力(OFF)ならすぐ。保持(HOLD)なら毎秒 PAN_ZERO_RATE 度で近づける。動作中(MOVING・方策の実行中・姿勢への移動)と停止中(STOPPED)は待つ(トルクが入ったまま急に変えると、送る角度が最大 5° とぶため)"""
        cc = dict(cfg.get('calib', {})); loc = dict(toml(lf).get('calib', {})) if os.path.exists(lf) else {}
        s.pan_zero = pan_zero_value(loc.get('pan_zero_deg', cc.get('pan_zero_deg', 0.0))); s.pan_zero_saved = s.pan_zero; s.calib_bak = ''; s.pan_zero_ramping = False; s.pan_zero_t = None; s.pz_log_t = None; s.pz_rows = []
        h = cc.get('safe_height_mm', PZ.Z_SAFE * 1000)
        if isinstance(h, bool) or not isinstance(h, (int, float)) or not 185 <= h <= 250: raise ValueError('safe_height_mm がおかしい(185〜250)')
        s.pose_z = float(h) / 1000; s.poses = {}
        for k, v in dict(cc.get('poses', {})).items():
            if not isinstance(v, list) or len(v) != 6 or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in v): raise ValueError(f'calib.poses の「{k}」がおかしい(6 個の数)')
            s.poses[str(k)] = [float(x) for x in v]
        s.pose = dict(phase='idle', name='', stage='', stage_i=0, n=0, progress=0.0, total_s=0.0, err_deg=None, msg=''); s.pose_move = None
    def place_cfg(s, pl):
        """(2026-12-13 段階 2)置く間の新しい動きの設定。どれも無ければ今までと同じ動き
        grip_range_deg = {ring_s = [0.5, 6.5], …}  つかんで手先が Z_CLEAR より上へ出たとき、握りの角度がこの外なら止める(A-2)
        hold_above_rod_s  置く間に入ったら、この秒だけ止まる(方策の時計も止める。B-1)
        descend_rate      >0: 置く間の腕の関節の速さの上限[度/秒]。腕が方策の目標より 1° 以上遅れている間は、方策の時計を止める(B-1)
        shift_move_mm = {"7" = [10.6, 0.0]}  7 手続けての k 手目だけ、持つ間に [土台から遠い向き, 横(腕から見て右 +)] にずらす[mm](A-4)
        pick_shift_move_mm = {"4" = [-4.0, -3.0]}  (T16)7 手続けての k 手目だけ、つかむ前(手の始めから持つまで)にずらす[mm]。遠い向き ±10、横 ±15"""
        g = dict(pl.get('grip_range_deg', {})); s.grip_range = {}
        for k, v in g.items():
            if k not in ('ring_s', 'ring_m', 'ring_l') or not isinstance(v, list) or len(v) != 2 or not -10 <= float(v[0]) < float(v[1]) <= 100: raise ValueError('grip_range_deg がおかしい(ring_s・ring_m・ring_l = [下, 上])')
            s.grip_range[k] = (float(v[0]), float(v[1]))
        s.hold_s, s.desc_rate = float(pl.get('hold_above_rod_s', 0.0)), float(pl.get('descend_rate', 0.0))
        if not (0 <= s.hold_s <= 3 and (s.desc_rate == 0 or 2 <= s.desc_rate <= 90)): raise ValueError('hold_above_rod_s(0〜3)か descend_rate(0 か 2〜90)がおかしい')
        s.pick_lift = {}      # (2026-12-13)元の段 → つかむとき手を上げる量[mm]。例 {"0" = 4.0}
        for k, v in dict(pl.get('pick_lift_mm', {})).items():
            if str(k) not in ('0', '1', '2') or not 0 <= float(v) <= 10: raise ValueError('pick_lift_mm がおかしい("0"・"1"・"2" = 0〜10 mm)')
            s.pick_lift[int(k)] = float(v)
        s.pick_lift_piece = {}      # (2026-12-13)コマ → 上げる量[mm]。段の値より先に使う。例 {ring_l = 0.0}
        for k, v in dict(pl.get('pick_lift_piece_mm', {})).items():
            if k not in ('ring_s', 'ring_m', 'ring_l') or not 0 <= float(v) <= 10: raise ValueError('pick_lift_piece_mm がおかしい(ring_s・ring_m・ring_l = 0〜10 mm)')
            s.pick_lift_piece[k] = float(v)
        s.shift_move = {}
        for k, v in dict(pl.get('shift_move_mm', {})).items():
            if str(k) not in [str(i) for i in range(1, 8)] or not isinstance(v, list) or len(v) != 2 or not all(-30 <= float(x) <= 30 for x in v): raise ValueError('shift_move_mm がおかしい("1"〜"7" = [遠い向き, 横]、−30〜30)')
            s.shift_move[int(k)] = (float(v[0]), float(v[1]))
        s.pick_shift = {}
        for k, v in dict(pl.get('pick_shift_move_mm', {})).items():
            if str(k) not in [str(i) for i in range(1, 8)] or not isinstance(v, list) or len(v) != 2 or not (-10 <= float(v[0]) <= 10 and -15 <= float(v[1]) <= 15): raise ValueError('pick_shift_move_mm がおかしい("1"〜"7" = [遠い向き −10〜10, 横 −15〜15])')
            s.pick_shift[int(k)] = (float(v[0]), float(v[1]))
        s.pick_close = {}      # (T38)閉じる前の手の寄せ。{"4" = {dr, dt, dz, back_deg}}。既定は {}(何もしない)
        pc = pl.get('pick_close_move', {})
        if not isinstance(pc, dict): raise ValueError('pick_close_move がおかしい({"4" = {dr = …, dt = …, dz = …, back_deg = …}})')
        for k, v in pc.items():
            if str(k) not in [str(i) for i in range(1, 8)] or not isinstance(v, dict) or any(x not in ('dr', 'dt', 'dz', 'back_deg') for x in v) or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in v.values()): raise ValueError('pick_close_move がおかしい("1"〜"7" = {dr, dt, dz, back_deg} の数だけ)')
            c = dict(dr=float(v.get('dr', 0.0)), dt=float(v.get('dt', 0.0)), dz=float(v.get('dz', 0.0)), back_deg=float(v.get('back_deg', 0.0)))
            if not (-12 <= c['dr'] <= 5 and -10 <= c['dt'] <= 10 and 0 <= c['dz'] <= 6 and (c['back_deg'] == 0 or 18 <= c['back_deg'] <= 60)): raise ValueError('pick_close_move の範囲がおかしい(dr −12〜5、dt −10〜10、dz 0〜6 mm、back_deg 0 か 18〜60)')
            s.pick_close[int(k)] = c
        s.regrasp_th = {}      # (T62)つかみ直し。7 手続けての手ごとの閾値[度]。閉じて握りが落ち着いた時の g がこれより大なら、持ち上げる前に開いて閉じ直す。既定 {}(何もしない)
        rg = pl.get('regrasp_g_th_deg', {})
        if not isinstance(rg, dict): raise ValueError('regrasp_g_th_deg がおかしい({"2" = 9.0, "7" = 4.5})')
        for k, v in rg.items():
            if str(k) not in [str(i) for i in range(1, 8)] or isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not 0.5 <= v <= 40: raise ValueError('regrasp_g_th_deg がおかしい("1"〜"7" = 0.5〜40 度)')
            s.regrasp_th[int(k)] = float(v)
        n = pl.get('regrasp_max', 1)
        if isinstance(n, bool) or not isinstance(n, int) or not 0 <= n <= 3: raise ValueError('regrasp_max がおかしい(0〜3 の整数。0 = つかみ直さずに止める)')
        s.regrasp_max = n
        lf = pl.get('regrasp_lift_mm', 3.0)      # (T65)つかみ直しで、開いたあと手を持ち上げる量[mm]。regrasp_shift_mm があるときだけ使う
        if isinstance(lf, bool) or not isinstance(lf, (int, float)) or not math.isfinite(lf) or not 0 <= lf <= 10: raise ValueError('regrasp_lift_mm がおかしい(0〜10 mm)')
        s.regrasp_lift = float(lf)
        sh = pl.get('regrasp_shift_mm', [])      # (T65)i 回目のつかみ直しでずらす [遠い向き, 横(右 +)] mm(足し算)。既定 [] = ずらさない
        ok = isinstance(sh, (list, tuple)) and len(sh) <= 3 and all(isinstance(v, (list, tuple)) and len(v) == 2 and all(not isinstance(x, bool) and isinstance(x, (int, float)) and math.isfinite(x) and abs(x) <= 5 for x in v) for v in sh)
        if not ok or any(abs(sum(v[i] for v in sh)) > 8 for i in (0, 1)): raise ValueError('regrasp_shift_mm がおかしい([[遠い向き, 横], …] 3 つまで。1 つの値は ±5 mm、合計は ±8 mm)')
        s.regrasp_shift = [(float(v[0]), float(v[1])) for v in sh]
        j = pl.get('place_grip_jump_deg', 0.0)      # (T62)置く間に、握りの角度が入った時からこれ以上変わったら、当たりとして止めて持ち上げる。0 = 見ない
        if isinstance(j, bool) or not isinstance(j, (int, float)) or not math.isfinite(j) or not (j == 0 or 0.5 <= j <= 20): raise ValueError('place_grip_jump_deg がおかしい(0 か 0.5〜20 度)')
        s.grip_jump = float(j)
        def num(k, d, lo, hi, zero=False):      # (T66)当たったら手をずらして探す。既定は働かない
            v = pl.get(k, d)
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not ((zero and v == 0) or lo <= v <= hi): raise ValueError(f'{k} がおかしい({"0 か " if zero else ""}{lo:g}〜{hi:g})')
            return float(v)
        s.search_load = num('search_load_pct', 0.0, 1, 50, True); s.search_lift = num('search_lift_mm', 2.0, 0, 10); s.search_hit_s = num('search_hit_s', 0.15, 0, 1); s.search_rate = num('search_rate_mm_s', 5.0, 0.5, 20)
        s.search_follow = num('search_follow_deg', 0.0, 0.3, 5, True); s.search_probe = num('search_probe_mm', 4.0, 1, 10); s.search_max_s = num('search_max_s', 8.0, 1, 30)
        sd = pl.get('search_dirs_mm', [])
        if not isinstance(sd, list) or len(sd) > 6 or any(not isinstance(v, (list, tuple)) or len(v) != 2 or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) or abs(x) > 5 for x in v) for v in sd): raise ValueError('search_dirs_mm がおかしい([[遠い向き, 横], …] 6 つまで、1 つの値は ±5 mm)')
        s.search_dirs = [(float(v[0]), float(v[1])) for v in sd]
        pf = pl.get('search_pan_first', False)
        if not isinstance(pf, bool): raise ValueError('search_pan_first がおかしい(true か false)')
        s.search_pan_first = pf
        rg = pl.get('release_guard', True)      # (T79)放す前の確かめ: 方策が指を開き始めた瞬間に、肩の負荷が release_guard_load_pct より負(押す向き)なら、放さず上げて止める
        if not isinstance(rg, bool): raise ValueError('release_guard がおかしい(true か false)')
        s.release_guard = rg; s.release_guard_load = num('release_guard_load_pct', 0.0, -10, 10)
        rm = pl.get('release_retry_max', 2)      # (T82)確かめで止める代わりに、握ったまま棒の先より上へ戻し、ずらして下ろし直す回数(0 = しない = T79 と同じ)
        if isinstance(rm, bool) or not isinstance(rm, int) or not 0 <= rm <= 3: raise ValueError('release_retry_max がおかしい(0〜3 の整数)')
        rd = pl.get('release_retry_dirs_mm', [[0, 0], [0, 4], [0, -4]])
        if not isinstance(rd, list) or len(rd) > 3 or any(not isinstance(v, (list, tuple)) or len(v) != 2 or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) or abs(x) > 12 for x in v) for v in rd): raise ValueError('release_retry_dirs_mm がおかしい([[遠い向き, 横], …] 3 つまで、1 つの値は ±12 mm)')
        s.release_retry_max = rm; s.release_retry_dirs = [(float(v[0]), float(v[1])) for v in rd]
        rk = pl.get('release_retry_dirs_by_k', {})      # (T105)手ごとの下ろし直しの並び。ある手は画像の e で横に寄せず、この並び(奥行き)で下ろし直す
        if not isinstance(rk, dict) or any(not str(k).isdigit() or not 1 <= int(k) <= 7 or not isinstance(v, list) or not 1 <= len(v) <= 3 or any(not isinstance(w, (list, tuple)) or len(w) != 2 or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) or abs(x) > 12 for x in w) for w in v) for k, v in rk.items()): raise ValueError('release_retry_dirs_by_k がおかしい({"7" = [[-5, 0], [-10, 0]]} の形。手 1〜7、1〜3 個、1 つの値は ±12 mm)')
        s.release_retry_by_k = {int(k): [(float(w[0]), float(w[1])) for w in v] for k, v in rk.items()}
        ca = pl.get('cam_after_check', 'stop')      # (T84)各手の終わりに cam2 で入ったかを見る。'off' = 見ない / 'log' = 記録だけ / 'stop' = 入っていなければ次の手へ進まず止める
        if ca not in ('off', 'log', 'stop'): raise ValueError('cam_after_check がおかしい("off" か "log" か "stop")')
        cw = pl.get('cam_watch_log', True)      # 置く間の画像の測り(隙間・ずれ・傾き)を記録に残す
        if not isinstance(cw, bool): raise ValueError('cam_watch_log がおかしい(true か false)')
        s.cam_after = ca; s.cam_watch = cw
        if ca != 'off' and getattr(s, 'ca_over', None): s.cam_after = s.ca_over      # (T95)画面の切り替え(止める / 記録だけ)は、設定を読み直しても保つ
        rc = pl.get('release_retry_cam', True)      # (T85)下ろし直しのずらしの量と向きを、画像の e(コマの底と棒の左右のずれ)から決める。false = 今までの並び(release_retry_dirs_mm)
        if not isinstance(rc, bool): raise ValueError('release_retry_cam がおかしい(true か false)')
        sg = pl.get('release_retry_cam_sign', {'-60': 0, '0': 0, '60': -1})      # 台座(行き先の棒の角度)ごとの、画像の右(e +)と腕の横 dt + の対応。dt = −符号 × e。0 = その台座では画像を使わない(画像の横が dt の向きと直交に近く、向きが決められない)
        if not isinstance(sg, dict) or set(sg) != {'-60', '0', '60'} or any(isinstance(v, bool) or v not in (-1, 0, 1) for v in sg.values()): raise ValueError('release_retry_cam_sign がおかしい({"-60" = 0, "0" = -1, "60" = -1} の形。値は -1・0・1)')
        s.release_retry_cam = rc; s.release_retry_cam_sign = {int(k): int(v) for k, v in sg.items()}
        hc = pl.get('hover_cam', True)      # (T89)待つ間の補正: 置く間に入って待つ間に、画像の e の基準との差 Δ が線以上なら、下ろす前に cmo の横をずらす
        if not isinstance(hc, bool): raise ValueError('hover_cam がおかしい(true か false)')
        hl = pl.get('hover_cam_line_mm', 9.0)
        if isinstance(hl, bool) or not isinstance(hl, (int, float)) or not math.isfinite(hl) or not 2 <= hl <= 30: raise ValueError('hover_cam_line_mm がおかしい(2〜30)')
        hg = pl.get('hover_cam_gain', {'-60': 0.0, '0': 0.0, '60': -0.96})
        if not isinstance(hg, dict) or set(hg) != {'-60', '0', '60'} or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > 2 for v in hg.values()): raise ValueError('hover_cam_gain がおかしい({"-60" = 0.0, "0" = 0.0, "60" = -0.96} の形。値は ±2 以内)')
        hk = pl.get('hover_cam_by_k', {'4': [6.0, 3.0]})      # (T92)手 k ごとの [線 mm, 寄せる先の Δ mm]。書いてない手は [hover_cam_line_mm, 0]。右の台座の 4 手目は、入った手の Δ の中央が +3.2、入らなかった手が +6.7〜+10.8
        if not isinstance(hk, dict) or any(not (isinstance(k, str) and k.isdigit() and 1 <= int(k) <= 7) or not isinstance(v, list) or len(v) != 2 or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in v) or not 2 <= v[0] <= 30 or abs(v[1]) >= v[0] for k, v in hk.items()): raise ValueError('hover_cam_by_k がおかしい({"4" = [6.0, 3.0]} の形。手 1〜7、線 2〜30 mm、寄せる先は ±線 未満)')
        s.hover_cam = hc; s.hover_cam_line = float(hl); s.hover_cam_gain = {int(k): float(v) for k, v in hg.items()}; s.hover_cam_by_k = {int(k): (float(v[0]), float(v[1])) for k, v in hk.items()}
        hd = pl.get('hover_cam_dep_by_k', {'4': [12.0, 9.0]})      # (T94)手 k ごとの [奥行き dep の基準 mm, 線 mm]。待つ間の dep が線未満(外へ寄っている)なら、遠い向きを dr = (dep − 基準)/0.96 だけ内へずらす。書いてない手はしない
        if not isinstance(hd, dict) or any(not (isinstance(k, str) and k.isdigit() and 1 <= int(k) <= 7) or not isinstance(v, list) or len(v) != 2 or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in v) or not -30 <= v[1] < v[0] <= 40 for k, v in hd.items()): raise ValueError('hover_cam_dep_by_k がおかしい({"4" = [12.0, 9.0]} の形。手 1〜7、[基準, 線] で 線 < 基準、−30〜40 mm)')
        s.hover_cam_dep_by_k = {int(k): (float(v[0]), float(v[1])) for k, v in hd.items()}
        ht = pl.get('hover_top_by_k', {})      # (T109)手 k ごとの [目標 mm, 係数 mm/mm, 上限 mm]。待つ間の上の口のずれ e_top が 目標 + HV_TOP_DEAD を越えたら、奥行きを dr = −(e_top − 目標)/係数 だけ手前へ(上限まで)
        if not isinstance(ht, dict) or any(not (isinstance(k, str) and k.isdigit() and 1 <= int(k) <= 7) or not isinstance(v, list) or len(v) != 3 or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in v) or not (-30 <= v[0] <= 30 and 0.3 <= v[1] <= 2.0 and 0 <= v[2] <= RR_CAM_MAX) for k, v in ht.items()): raise ValueError('hover_top_by_k がおかしい({"7" = [10.5, 0.75, 8.0]} の形。目標 ±30 mm、係数 0.3〜2.0、上限 0〜12 mm)')
        s.hover_top_by_k = {int(k): (float(v[0]), float(v[1]), float(v[2])) for k, v in ht.items()}
        jr = pl.get('release_retry_joint_rate_deg_s', 20.0)      # (T88)下ろし直しで上げ下げする間の、関節の速さの上限[度/秒](追従の差が 4° の内に収まる速さ。5〜60)
        if isinstance(jr, bool) or not isinstance(jr, (int, float)) or not math.isfinite(jr) or not 5 <= jr <= 60: raise ValueError('release_retry_joint_rate_deg_s がおかしい(5〜60)')
        s.release_retry_joint_rate = float(jr)
        sc_ = pl.get('search_cam', True)      # (T86)探しの向きと量を、画像(同じ手の基準 cam_e_base_mm からの差)で決める。最初に試し、当たれば search_dirs_mm の並びへ。台座の符号は release_retry_cam_sign(0 の台座は画像を使わない)
        if not isinstance(sc_, bool): raise ValueError('search_cam がおかしい(true か false)')
        eb = pl.get('cam_e_base_mm', {'1': 13.8, '2': -8.9, '3': -6.5, '4': 12.3, '5': -7.1, '6': 15.2, '7': 22.6})      # 手の番号 k ごとの、待つ間の画像の e(コマの底 − 棒、画像の右 +)の中央値。155320・170723 の入った手から
        if not isinstance(eb, dict) or any(k not in {'1', '2', '3', '4', '5', '6', '7'} or isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > 60 for k, v in eb.items()): raise ValueError('cam_e_base_mm がおかしい({"1" = 13.8, …} 手の番号 1〜7、値は ±60 mm 以内)')
        s.search_cam = sc_; s.cam_e_base = {int(k): float(v) for k, v in eb.items()}
        gn = pl.get('search_cam_gain', {'-60': [0.0, 0.5], '0': [0.0, 0.0], '60': [1.0, 0.0]})      # (T87)台座(行き先の棒の角度)ごとの、基準との差 Δ から最初に試すずらしへの利得 [dt 用, dr 用](dt = 利得 × Δ、dr = 利得 × Δ、上限 12 mm)。0 = その軸は動かさない
        if not isinstance(gn, dict) or set(gn) != {'-60', '0', '60'} or any(not isinstance(v, list) or len(v) != 2 or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) or abs(x) > 2 for x in v) for v in gn.values()): raise ValueError('search_cam_gain がおかしい({"-60" = [0.0, 0.5], "0" = [0.0, 0.0], "60" = [1.0, 0.0]} の形。値は [dt, dr]、±2 以内)')
        s.search_cam_gain = {int(k): (float(v[0]), float(v[1])) for k, v in gn.items()}
        sb = pl.get('search_dirs_by_stand_mm', {'-60': [[-6, 0], [-9, 0], [-12, 0], [-6, 3], [-6, -3], [-3, 0]]})      # (T87)台座(行き先の棒の角度)ごとの探しの並び。あれば、その台座では search_dirs_mm の代わりに使う。左(−60)は dr −3・−5 で入らなかった(0/3)ので、奥行きを大きい順に
        if not isinstance(sb, dict) or any(k not in ('-60', '0', '60') or not isinstance(v, list) or len(v) > 6 or any(not isinstance(w, (list, tuple)) or len(w) != 2 or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) or abs(x) > 12 for x in w) for w in v) for k, v in sb.items()): raise ValueError('search_dirs_by_stand_mm がおかしい({"-60" = [[遠い向き, 横], …]} 台座は -60・0・60、6 つまで、1 つの値は ±12 mm)')
        s.search_dirs_by = {int(k): [(float(w[0]), float(w[1])) for w in v] for k, v in sb.items()}
        def ks(k, dflt=(4,)):      # (T100)手の番号の並び(1〜7)
            v = pl.get(k, list(dflt))
            if not isinstance(v, list) or len(v) > 7 or any(isinstance(x, bool) or not isinstance(x, int) or not 1 <= x <= 7 for x in v): raise ValueError(f'{k} がおかしい([4] の形。手の番号 1〜7 の整数)')
            return [int(x) for x in v]
        def bl(k):
            v = pl.get(k, False)
            if not isinstance(v, bool): raise ValueError(f'{k} がおかしい(true か false)')
            return v
        s.hover_probe = bl('hover_probe'); s.probe_k = ks('hover_probe_k')      # (T100)試し A: 待つ間に奥行き dr を段ごとに変えて止め、画像の値を測る
        pd = pl.get('hover_probe_dr_mm', [0.0, -3.0, -6.0, 0.0])
        if not isinstance(pd, list) or not 1 <= len(pd) <= 6 or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) or abs(x) > 8 for x in pd): raise ValueError('hover_probe_dr_mm がおかしい([0.0, -3.0, -6.0, 0.0] の形。1〜6 個、各 ±8 mm 以内)')
        s.probe_dr = [float(x) for x in pd]; s.probe_hold = num('hover_probe_hold_s', 2.0, 0.5, 5)
        s.top_k = ks('cam_top_k', (7,))      # (T108)上の口のずれ e_top を測って残す手(空 = 測らない)。記録だけ(腕の動き・判定には使わない)
        s.tilt_k = ks('cam_after_tilt_k', ()); s.tilt_deg = num('cam_after_tilt_deg', 25.0, 10, 60)      # (T103)放した後の確かめで、斜めに乗ったコマを見る手(空 = 見ない)と、その線[度](主軸の角 |ax| がこれより大きければ ng)
        s.grip_corr = bl('grip_offset_corr'); s.grip_k = ks('grip_offset_k')      # (T100)試し B: 左の台座でつかんで持ち上げた直後(z150)の D が線以下なら、置く間の待つ間に奥行きを内へ |D| × 利得 寄せる
        s.grip_line = num('grip_offset_line_mm', -2.5, -10, 0); s.grip_gain = num('grip_offset_gain', 1.0, 0, 2); s.grip_max = num('grip_offset_max_mm', 8.0, 0, 8)
        if getattr(s, 'probe_over', None) is not None: s.hover_probe = s.probe_over      # (T100)画面の切り替えは、設定を読み直しても保つ
        if getattr(s, 'grip_over', None) is not None: s.grip_corr = s.grip_over
        for k, v in (getattr(s, 'top_over', None) or {}).items(): s.hover_top_by_k[k] = (v[0], s.hover_top_by_k.get(k, (0.0, HV_TOP_GAIN, 0.0))[1], v[1])      # (T109)画面で変えた目標・上限は、設定を読み直しても保つ(係数は設定のまま)
    def _open(s):
        """記録のフォルダを新しく作る(起動したとき、腕をつなぎ替えたとき)"""
        d = os.path.join(s.kit, 'data', time.strftime('%Y%m%d_%H%M%S')); n = 1
        while os.path.exists(d if n == 1 else f'{d}_{n}'): n += 1
        s.dir = d if n == 1 else f'{d}_{n}'; os.makedirs(s.dir); old = s.f
        f = open(os.path.join(s.dir, 'motor.csv'), 'w', newline='', encoding='utf-8'); w = csv.writer(f)
        w.writerow(['unix', 'mono', 'state', 'reason', 'owner'] + [f'{k}_{j}' for k in ['model', 'target', 'cmd', 'present'] + TEL for j in JOINTS] + [f'assist_{j}' for j in JOINTS[:5]] + ['shift_mm', 'shift_t_mm', 'pick_lift_mm', 'close_dr_mm', 'close_dt_mm', 'close_dz_mm', 'close_phase', 'regrasp_phase', 'regrasp_n', 'regrasp_g_deg', 'place_grip_d_deg', 'regrasp_dr_mm', 'regrasp_dt_mm', 'search_phase', 'search_i', 'search_dr_mm', 'search_dt_mm', 'search_z_hit_mm', 'search_e_mm', 'release_load_pct', 'release_guard', 'retry_phase', 'retry_i', 'retry_m_pct', 'cam_after', 'cam_after_why', 'cam_img_age_s', 'cam_e_lat_mm', 'cam_e_dep_mm', 'cam_tilt_deg', 'cam_gap_mm', 'retry_e_src', 'retry_e_mm', 'retry_dt_mm', 'sr_cam_src', 'sr_cam_e_mm', 'sr_cam_delta_mm', 'sr_cam_dt_mm', 'sr_cam_dr_mm', 'hover_e_mm', 'hover_delta_mm', 'hover_dt_mm', 'hover_after_delta_mm', 'hover_dep_mm', 'hover_dr_mm', 'hover_after_dep_mm', 'grip_d_mm', 'grip_dr_mm', 'probe_i', 'probe_dr_mm', 'cam_top_mm']); s.f, s.w = f, w      # shift_t_mm: 横のずらし(2026-12-13 に足した列。土台の角度 = 見かけ + shift_t_mm / 1000 / R_PAN [rad])
        if old: old.close()
        cal = None
        if getattr(s.arm, 'cal', None):
            with open(s.arm.file, encoding='utf-8') as g: cal = json.load(g)
        with open(os.path.join(s.dir, 'meta.json'), 'w', encoding='utf-8') as g: json.dump(dict(start=time.time(), backend=s.arm.name, joints=JOINTS, unit='deg', hz=s.hz, config=s.cfg, calibration=cal), g, ensure_ascii=False, indent=1)
        with open(os.path.join(s.dir, 'episodes.csv'), 'w', newline='', encoding='utf-8') as g: csv.writer(g).writerow(['start_unix', 'end_unix', 'model', 'mode', 'k', 'piece', 'src', 'dst', 'src_level', 'dst_level', 'end_reason', 'result', 'note'])
    def compare(s, d):
        """シミュレーションのデモと比べる。重い計算なので、別のプログラムで行う"""
        rec, k, name = d.get('record'), d.get('k'), d.get('model')
        if not isinstance(rec, str) or os.path.basename(rec) != rec or not os.path.isfile(os.path.join(s.kit, 'data', rec, 'episodes.csv')): raise ValueError('記録が無い')
        if type(k) is not int or not 1 <= k <= 9999: raise ValueError('手の番号が違う')
        if name not in [m['dir'] for m in s.model.models()]: raise ValueError('モデルが無い')
        ref = os.path.join(s.kit, 'models', name, 'sim_ref')
        if not os.path.isdir(ref): raise ValueError('このモデルには、シミュレーションのデモが無い')
        if s.cmp['phase'] == 'running': raise ValueError('計算中')
        s.cmp = dict(phase='running', message='計算中', file=''); dr = os.path.join(s.kit, 'data', rec); out = os.path.join(dr, f'compare_{k}.json')
        def go():
            try:
                p = subprocess.run([sys.executable, os.path.join(HERE, 'compare.py'), dr, str(k), ref, out], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, encoding='utf-8', timeout=120, env={**os.environ, 'PYTHONIOENCODING': 'utf-8'})
                r = dict(phase='done', message='', file=f'data/{rec}/compare_{k}.json') if p.returncode == 0 else dict(phase='error', message=p.stdout.strip()[-200:] or '計算のプログラムが失敗した', file='')
            except Exception as e: r = dict(phase='error', message=repr(e), file='')
            s.cmp = r
        if s.f: s.f.flush()
        threading.Thread(target=go, daemon=True).start()
    def reconnect(s):
        """(T33)通信が切れた腕(書き込みが続けて失敗した・読めなくなった)を、さっきと同じ種類・ポートでつなぎ直す。ポートを閉じて開き直し、原点・トルクの状態を読み直す。
        つないだあとは脱力(OFF)の状態で、人がトルクを入れ直すまで指令を出さない"""
        k, p = getattr(s, 'conn', (None, ''))
        if k not in ('real', 'fake'): raise ValueError('つなぎ直す腕が分からない(画面の「接続」でつなぎ直す)')
        if not (getattr(s.arm, 'comm_down', False) or time.perf_counter() - s.t_read > 1): raise ValueError('通信は切れていない。止まっているなら「停止を解く」、トルクが抜けたなら入れ直す')
        s.connect(dict(kind=k, port=p), again=True)
    def connect(s, d, again=False):
        """腕をつなぎ替える。脱力しているときだけ(通信が切れているときは、いつでも)"""
        kind = d.get('kind')
        if kind not in ('mock', 'fake', 'real', 'none'): raise ValueError('kind が違う')
        dead = time.perf_counter() - s.t_read > 1 or getattr(s.arm, 'comm_down', False)      # 通信が切れているとき(T33: 書き込みが続けて失敗したときも)は、トルクが入っていても、いつでもつなぎ直せる
        if (s.safe.state != 'OFF' or getattr(s.arm, 'link', {}).get('torque')) and not dead: raise ValueError('先に脱力する')
        if s.model.phase not in ('idle', 'ready'): raise ValueError('モデルの手を終えてから')
        if s.homing.phase != 'idle' and not dead: raise ValueError('原点合わせを終えるか、やめてから')
        if hasattr(s.arm, 'close'): s.arm.close()
        s.safe.arm_off(); s.safe.slow = True; s.homing = Homing(); s.arm, s.present, s.tel, s.t_read, s.err = NoArm(), None, {}, -1e9, ''
        arms = os.path.join(s.kit, 'config', 'arms'); s.conn = (kind, str(d.get('port', '')))
        try:
            if kind == 'mock': s.arm = MockArm()
            elif kind == 'fake':
                from fake_sts import FakePort
                s.arm = StsArm(FakePort(), '模擬サーボ', os.path.join(arms, 'fake.json'), 'fake')
            elif kind == 'real': s.arm = open_real(str(d.get('port', '')), os.path.join(arms, 'arm01.json'))
        finally:
            if s.dir: s._open()
            s._event('つなぎ直し' if again else 'つなぎ替え', f'{kind} {d.get("port", "")} → {s.arm.name}')
    def tick(s):
        with s.lock:
            now = time.perf_counter()
            try: s.present, s.t_read, s.err = s.down(s.arm.read(now)), now, ''; s.tel = s.arm.telemetry()      # ここから先の角度は、高さを足す前の「見かけの角度」
            except Exception as e: s.err = str(e)
            if getattr(s.arm, 'lost', False) and s.safe.state in ('HOLD', 'MOVING'): s.safe.stop('腕のトルクが抜けたか、電源が切れた', None)
            if s.homing.phase == 'range': s.homing.feed(getattr(s.arm, 'raw', None))
            s.stage = s._stage(); s._shift(); s._pick_lift(); s._close_move(now); s._regrasp(now); s._camcheck(now); s._grip(now); s._place(now); s._pose_step(now); s._pan_zero_step(now)
            was = s.safe.state; cmd = s.safe.step(s.present, s.t_read, now)
            if cmd is not None:
                u = None
                try: u = s.up(s.assist.apply(s.safe.state, cmd, s.present, s.t_read, now))
                except Exception as e:      # (T86)高さ・ずらしの足しが大きすぎて up() が書くのを拒んだ(1 関節が上限を越える)。USB の失敗ではない
                    s.err = str(e)
                    if s.safe.state != 'STOPPED': s.safe.stop(s._add_msg(e), s.present)
                if u is not None:
                    try: s.arm.write(u)
                    except Exception as e: s.err = str(e); s.safe.stop('腕への送信に失敗(USB が切れた可能性)。ケーブルを確かめて「つなぎ直す」を押す', None)      # T33: 一瞬の失敗は arm.write が見逃す。続いたときだけここへ来る
            else: s.assist.reset()
            if getattr(s.arm, 'comm_down', False): s.err = s.arm.comm_msg      # 知らせを、読み取りの成功で消さない(つなぎ直すか、トルクを入れ直すまで)
            s._drain_events()
            if was != 'STOPPED' and s.safe.state == 'STOPPED': s.model.cancel(s.safe.reason)
            pzr, s.pz_rows = s.pz_rows, []
            row = (time.time(), now, s.safe.state, s.safe.reason, s.safe.owner, s.model.action, s.safe.target, cmd, s.present, dict(s.tel), s.w, list(s.assist.bias), s.dr * 1000, s.dt * 1000, s.dpz * 1000, s.cmo[0] * 1000, s.cmo[1] * 1000, s.cmo[2] * 1000, s.cm['phase'], s.rg['phase'], s.rg['n'], s.rg['g'], s.pgd, s.rg['dr'], s.rg['dt'], s.sr['phase'], s.sr['i'], s.sr['dr'], s.sr['dt'], s.sr['zh'], s.sr['e'], *((s.pl.get('ld_rel'), s.pl.get('guard') or '') if s.pl.get('key') == (s.model.t0, s.model.k) else (None, '')), s.rr['phase'], s.rr['n'], s.rr['m'], *s._cam_cols(), s.rr['e_src'], s.rr['e'], s.rr['dt_tot'] if s.rr['e_src'] else None, s.sr['cs']['src'], s.sr['cs']['e'], s.sr['cs']['delta'], s.sr['cs']['dt'], s.sr['cs'].get('dr'), *s._hv_cols(), *s._go_cols(), *s._pb_cols(), s._top_col()) if s.f else None
        s.n += 1
        if pzr and s.dir: s._pz_write(pzr)
        if row:
            try:
                e = [''] * 6; row[10].writerow([f'{row[0]:.3f}', f'{row[1]:.3f}', row[2], row[3], row[4] or ''] + [x for v in [*row[5:9], *[row[9].get(k) for k in TEL]] for x in ([f'{y:.2f}' for y in v] if v else e)] + [f'{y:.2f}' for y in row[11]] + [f'{row[12]:.2f}', f'{row[13]:.2f}', f'{row[14]:.2f}', f'{row[15]:.2f}', f'{row[16]:.2f}', f'{row[17]:.2f}', row[18], row[19], row[20], '' if row[21] is None else f'{row[21]:.2f}', '' if row[22] is None else f'{row[22]:.2f}', f'{row[23]:.2f}', f'{row[24]:.2f}', row[25], row[26], f'{row[27]:.2f}', f'{row[28]:.2f}', '' if row[29] is None else f'{row[29]:.2f}', '' if row[30] is None else f'{row[30]:.2f}', '' if row[31] is None else f'{row[31]:.2f}', row[32], row[33], row[34], '' if row[35] is None else f'{row[35]:.2f}', row[36], row[37], *('' if v is None else f'{v:.2f}' for v in row[38:43]), row[43], '' if row[44] is None else f'{row[44]:.2f}', '' if row[45] is None else f'{row[45]:.2f}', row[46], *('' if v is None else f'{v:.2f}' for v in row[47:51]), *('' if v is None else f'{v:.2f}' for v in row[51:58]), *('' if v is None else f'{v:.2f}' for v in row[58:60]), '' if row[60] is None else row[60], '' if row[61] is None else f'{row[61]:.2f}', '' if row[62] is None else f'{row[62]:.2f}'])      # (T94)待つ間の補正 7 列、(T100)試し B の 2 列・試し A の 2 列、(T108)上の口のずれ 1 列
                if s.n % s.hz == 0: s.f.flush()
                s.log_err = ''
            except Exception as ex: s.log_err = f'記録できない: {ex}'         # 記録が失敗しても、腕の制御は続ける
        if s.n % (5 * s.hz) == 0: s.disk = shutil.disk_usage(s.kit).free
    def _pan_zero_step(s, now):
        """(T28)土台の零点 pan_zero を、目標(pan_zero_saved = local.toml の値)へ効かせる。鍵の中で毎周期呼ぶ。
        OFF: すぐ(指令を送っていないので跳ねない)。HOLD で、動作中でない: 毎秒 PAN_ZERO_RATE 度で近づける(見かけの指令は変えず、送る角度だけがゆっくり動く)。
        MOVING・方策の実行中・姿勢への移動中・STOPPED: 動かさない(残りは、止まるか脱力するまで待つ)"""
        tgt = s.pan_zero_saved; last, s.pan_zero_t = s.pan_zero_t, now
        if abs(tgt - s.pan_zero) < 1e-9:
            if s.pan_zero_ramping: s.pan_zero_ramping = False; s._pz_log(now, 'done')
            return
        st = s.safe.state
        if st == 'OFF': s.pan_zero = tgt; s.pan_zero_ramping = False; s._pz_log(now, 'off'); return
        if st != 'HOLD' or s.pose_move is not None or s.model.phase == 'running':
            if s.pan_zero_ramping: s.pan_zero_ramping = False; s._pz_log(now, 'wait')
            return
        dt = 0.0 if not s.pan_zero_ramping or last is None else min(max(now - last, 0.0), PAN_ZERO_DT_MAX)
        if not s.pan_zero_ramping: s.pan_zero_ramping = True; s._pz_log(now, 'start')
        s.pan_zero += max(-PAN_ZERO_RATE * dt, min(PAN_ZERO_RATE * dt, tgt - s.pan_zero))
        if abs(tgt - s.pan_zero) < 1e-9: s.pan_zero = tgt; s.pan_zero_ramping = False; s._pz_log(now, 'done')
        elif s.pz_log_t is None or now - s.pz_log_t >= 1.0: s._pz_log(now, 'ramp')
    def _pz_log(s, now, ev):
        """実際に効いている零点の変わり方を、pan_zero.csv に残す列(鍵の中では溜めるだけ。書くのは鍵の外)。値が変わった記録(回の始めの値は meta.json)"""
        s.pz_log_t = now; s.pz_rows.append([f'{time.time():.3f}', f'{now:.3f}', f'{s.pan_zero:.4f}', f'{s.pan_zero_saved:.4f}', ev])
    def _pz_write(s, rows):
        try:
            p = os.path.join(s.dir, 'pan_zero.csv'); new = not os.path.exists(p)
            with open(p, 'a', newline='', encoding='utf-8') as f:
                w = csv.writer(f)
                if new: w.writerow(['unix', 'mono', 'value', 'target', 'event'])
                w.writerows(rows)
        except Exception as ex: s.log_err = f'零点の記録ができない: {ex}'
    def _event(s, kind, detail=''):
        """記録のフォルダの events.csv に、出来事(通信の失敗・やり直し・つなぎ直し)を 1 行足す。書けなくても、腕の制御は続ける"""
        if not s.dir: return
        f = os.path.join(s.dir, 'events.csv'); new = not os.path.exists(f)
        try:
            with open(f, 'a', newline='', encoding='utf-8') as g:
                w = csv.writer(g)
                if new: w.writerow(['unix', 'kind', 'detail'])
                w.writerow([f'{time.time():.3f}', kind, str(detail)[:300]])
        except OSError: pass
    def _drain_events(s):
        ev = getattr(s.arm, 'events', None)
        while ev:
            t, m = ev.pop(0); s._event('腕', m)
    def _stage(s):
        """(T16)この周期の手の段階。'pick' = この手でまだ持っていない、'hold' = 持っている、'done' = 放した後、
        None = 走っていない・止まっている・角度が読めない(ずらしと上げる量を保つ。E0・E7)。持った・放したは手ごとに s.plk = [手, 持った, 放した] に覚える"""
        m = s.model
        if m.phase != 'running' or s.safe.state == 'STOPPED' or m.k >= len(m.moves) or s.present is None: return None
        key = (m.t0, m.k)
        if s.plk is None or s.plk[0] != key: s.plk = [key, False, False]
        if m.held: s.plk[1] = True
        elif s.plk[1]: s.plk[2] = True
        return 'done' if s.plk[2] else 'hold' if m.held else 'pick'
    def _ramp(s, cur, tgt):
        """量を、手先が Z_CLEAR より上のときだけ、毎秒 20 mm で目標へ近づける(コマ・台座の近くで急に変えない)"""
        if tgt == cur or lift.hand_z(s.present) <= lift.Z_CLEAR: return cur
        return cur + max(-0.02 / s.hz, min(0.02 / s.hz, tgt - cur))
    def _shift(s):
        """ずらし(奥行き dr、横 dt。横は腕から見て右 +、棒の所の mm)。目標は段階で選ぶ:
        つかむ前: pick_shift_move_mm[手](T16)/ 持つ間: shift_mm[コマ] + shift_move_mm[手] / 放した後: 0。手ごとの値は 7 手続けてのときだけ。
        止まっている・走っていない間は保つ(E7)。脱力(OFF)で 0"""
        if s.safe.state == 'OFF': s.dr = s.dt = 0.0; return
        if s.stage is None: return
        m = s.model; k = m.k + 1; seven = m.mode in ('seven', 'seven_auto')
        if s.stage == 'pick': base, mv = 0.0, s.pick_shift.get(k, (0.0, 0.0)) if seven else (0.0, 0.0)
        elif s.stage == 'hold': base, mv = s.shift.get(m.moves[m.k]['piece'], 0.0), s.shift_move.get(k, (0.0, 0.0)) if seven else (0.0, 0.0)
        else: base, mv = 0.0, (0.0, 0.0)
        s.dr = s._ramp(s.dr, (base + mv[0]) / 1000); s.dt = s._ramp(s.dt, mv[1] / 1000)
    def _pick_lift(s):
        """(2026-12-13)段 0 などのコマを高い所でつかむため、手を上げる(段ごとの pick_lift_mm、コマごとの pick_lift_piece_mm が先)。
        つかむ前: 土台の角度が元の棒の ±20° 以内のとき上げる。持っている間: 同じ量を保つ(コマが手に対して下がった分、置く高さを戻す)。放したら 0。
        毎秒 20 mm で近づけ、手先が Z_CLEAR より上にあるときだけ変える。止まっている・走っていない間は保つ(T16、E0。前は「すぐ 0」で、止まった瞬間に手先が 4 mm 下がった)。脱力(OFF)で 0"""
        if s.safe.state == 'OFF': s.dpz = 0.0; return
        if s.stage is None: return
        m = s.model; mv = m.moves[m.k]
        amt = s.pick_lift_piece.get(mv['piece'], s.pick_lift.get(int(mv['src_level']), 0.0)) / 1000 if (s.pick_lift or s.pick_lift_piece) and m.mode in ('one', 'seven', 'seven_auto') else 0.0
        if s.stage == 'done' or not amt: tgt = 0.0
        elif s.stage == 'hold': tgt = amt
        else: tgt = amt if abs(s.present[0] + mv['src']) < 20 else 0.0      # 土台の角度は、棒の角度と符号が逆
        s.dpz = s._ramp(s.dpz, tgt)
    def _camcheck(s, now):
        """(T84)カメラの確かめ。周期の中でやるのは、時刻と土台の角度を覚える・頼みを置く・結果の辞書を読むだけ(画像は cam_check の糸だけが開く)。
        (1) 手の終わり(次の手へ移った・手が終わった)で、その手で方策が放していれば(pl['gdone'])、確かめの仕事を作る。終わりから 0.5〜2.5 秒の土台の角度を覚え、CAM_SEL 秒で画像を選んで頼む。
            結果が出るまで place_pause = 'cam'(上限 CAM_WAIT 秒)。「入っていない」かつ cam_after_check = 'stop' なら STOPPED。画像が無い・古い・読めない・時間切れは「判定できない」(止めない)。
        (2) 置く間(cam_watch_log)は、最新の画像の測りを頼み続ける(結果は列に書くだけ)"""
        m = s.model; ca = s.ca; wall = time.time(); on_a = s.cam_after != 'off'; on_w = s.cam_watch
        if not (on_a or on_w) or not s.dir or s.safe.state == 'OFF': ca['prev'] = ca['job'] = None; return
        running = m.phase == 'running' and m.mode in ('one', 'seven', 'seven_auto') and m.k < len(m.moves); key = (m.t0, m.k) if running else None; prev = ca['prev']
        if prev is not None and (not running or key != prev['key']):
            ended = (running and key[0] == prev['key'][0] and key[1] == prev['key'][1] + 1) or (not running and m.why == 'end')      # 次の手へ移った / 手が終わって待つ
            if on_a and ended and prev['gdone'] and ca['job'] is None:
                ca['seq'] += 1; ca['job'] = dict(id=ca['seq'], k=prev['k'], mv=prev['mv'], t_end=wall, samples=[], sent=False)
            ca['prev'] = prev = None
        if running:
            gd = s.pl.get('key') == key and bool(s.pl.get('gdone'))
            if prev is None: ca['prev'] = dict(key=key, k=m.k, mv=m.moves[m.k], gdone=gd)
            elif gd: prev['gdone'] = True
        w = s.cc.watch_last()      # (T85)置く間の e(画像から)を、新しい結果が出るたびに覚える(待つ間の分 = hover、下ろし直しの見直し用 = wlog)
        if w is not None and w.get('ok') and w.get('lat') is not None and w['t_done'] != ca.get('wt') and running and w.get('key') == key:
            ca['wt'] = w['t_done']; ca['wlog'].append((wall, wall - w['t_img'], float(w['lat']), float(w['dep']) if w.get('dep') is not None else None, float(w['theta']) if w.get('theta') is not None else None, float(w['top']) if w.get('top') is not None else None))      # (T94)4 つ目 = 奥行き dep、(T100)5 つ目 = 傾き θ、(T108)6 つ目 = 上の口のずれ e_top; del ca['wlog'][:-60]
            he = s.pl.get('hold_end')
            if s.pl.get('place') and he is not None and he - s.hold_s + 0.7 <= now <= he:
                if ca['hover']['key'] != key: ca['hover'] = dict(key=key, vals=[])
                ca['hover']['vals'].append(float(w['lat']))
        s._rodb(running, key, wall)      # (T108)右の台座が空のときの棒の全長の傾き
        job = ca['job']
        if job is not None:
            mv = job['mv']
            if not job['sent']:
                if s.present is not None: job['samples'].append((wall, abs(s.present[0] + float(mv['dst']))))
                if wall - job['t_end'] >= CAM_SEL:
                    t, _ = CC.choose_time(job['t_end'], job['samples']); job['sent'] = True; s.cc.submit_after(dict(id=job['id'], dir=s.dir, piece=mv['piece'], level=int(mv['dst_level']), dst=int(mv['dst']), t=t, now=wall, tilt=(s.tilt_deg if job['k'] + 1 in s.tilt_k else None)))
            else:
                r = s.cc.take_after(job['id'])
                if r is not None: s._cam_done(job, r, wall)
            if ca['job'] is job and wall - job['t_end'] > CAM_WAIT: s._cam_done(job, dict(verdict='判定できない', why=f'時間切れ({CAM_WAIT:g} 秒)'), wall)
        if on_w and s.pl.get('place') and s.safe.state == 'MOVING' and s.present is not None and running:
            mv = m.moves[m.k]; s.cc.warm(s.dir); s.cc.submit_watch(dict(key=key, dir=s.dir, piece=mv['piece'], dst=int(mv['dst']), zh=s._zact(s.present), top=(m.k + 1) in s.top_k))      # (T108)top = 上の口のずれも測る
    def _rodb(s, running, key, wall):
        """(T108)4 手目(右の台座が空 = 3 手目の後)の始めから TOP_B_WIN 秒の画像で、右の棒の全長の線の傾き b を別の糸で測る(cam_check.rod_b_full の中央値。範囲の外・測れない → 既定)。
        結果は cam_check の糸が記録ごとに覚え(上の口のずれ e_top の棒の線の傾き)、ここは events.csv に 1 行書くだけ。上の口を測る手(cam_top_k)が無い・置く間の測りが切ってあるときはしない"""
        rb = s.ca.get('rb')
        if running and s.top_k and s.cam_watch and s.model.k == 3 and (rb is None or rb['key'] != key): rb = s.ca['rb'] = dict(key=key, t0=wall, sent=False, done=False)
        if rb is None or rb['done']: return
        if not rb['sent']:
            if wall - rb['t0'] >= TOP_B_WIN + 0.3: s.cc.submit_rodb(dict(id=rb['key'], dir=s.dir, t0=rb['t0'], t1=rb['t0'] + TOP_B_WIN)); rb['sent'] = True
            return
        r = s.cc.take_rodb(rb['key'])
        if r is None:
            if wall - rb['t0'] > TOP_B_WIN + 10: rb['done'] = True      # 糸が答えない(止まった)。書かない
            return
        rb['done'] = True
        try: s._event('棒の傾き', f'右 b {r["b"]:+.3f}({r["n"]} 枚' + ('' if r['src'] == 'meas' else f'。{r["why"]} → 既定') + ')')
        except Exception: pass
    def _top_col(s):
        """(T108)motor.csv の cam_top_mm。置く間の測りの新しい(1.5 秒以内・画像が 1 秒以内)結果に上の口のずれがあるときだけ"""
        wall = time.time(); w = s.cc.watch_last()
        if w is None or wall - w['t_done'] >= 1.5 or not w.get('t_img') or wall - w['t_img'] > CC.STALE: return None
        return w.get('top')
    def _cam_done(s, job, r, wall):
        """(T84)確かめの結果を受ける。'ng' かつ cam_after_check = 'stop' なら、次の手へ進まず止める"""
        v = r.get('verdict'); cam = {'入った': 'ok', '入っていない': 'ng'}.get(v, 'unknown'); why = r.get('why', ''); k = job['k'] + 1
        s.ca['job'] = None; s.ca['last'] = dict(k=k, cam=cam, why=why, t=wall, ms=r.get('ms'), age=r.get('age'), ax=r.get('ax'), tilt=(s.tilt_deg if job['k'] + 1 in s.tilt_k else None))
        try: s._event('カメラの確かめ', f'{k} 手目 {cam} {why} {r.get("ms", "")} ms' + ('' if r.get('ax') is None else f' ax {r["ax"]:+.0f}°'))      # (T103)主軸の角を出せた手は、文の終わりに ax
        except Exception: pass
        if cam == 'ng' and s.cam_after == 'stop' and s.safe.state in ('HOLD', 'MOVING'): s.safe.stop(f'{k} 手目: カメラで見ると、コマが' + ('斜めに乗っている' if why.startswith('斜め') else '棒に入っていない') + f'({why})', s.present)
    def _cam_cols(s):
        """(T84)motor.csv の cam_* 7 列。判定は結果が出てから 5 秒間、測りは新しい(1.5 秒以内)ものだけ"""
        wall = time.time(); l = s.ca['last']; a = (l['cam'], l['why'] if l['cam'] != 'ok' else '') if l and wall - l['t'] < 5 else ('', ''); w = s.cc.watch_last(); fresh = w is not None and wall - w['t_done'] < 1.5
        age = round(wall - w['t_img'], 3) if fresh and w.get('t_img') else None
        return (a[0], a[1], age, *((w.get('lat'), w.get('dep'), w.get('theta'), w.get('g')) if fresh and w.get('ok') and age is not None and age <= CC.STALE else (None, None, None, None)))      # 測りの値は、画像が 1 秒より前のものなら書かない
    def _place(s, now):
        """(2026-12-13 段階 2)置く間の確かめ。周期ごとに、安全の判断(safe.step)の前に呼ぶ。手ごとの状態は s.pl
        A-2: つかんで手先が Z_CLEAR より上へ出た最初の周期に、握りの角度を見る。B-1: 置く間の速さと止まり。B-2: 置く間の当たり"""
        m = s.model; s.safe.place_rate = None; s.pgd = None
        if s.up_lim != UP_LIM and s.rr['phase'] not in RR_BUSY and s.sr['phase'] in ('idle', 'fail') and s.present is not None:      # (T82)下ろし直しが終わり、足した量が小さく戻ったら、元の上限へ
            try: s.up(s.present, UP_LIM); s.up_lim = UP_LIM
            except ValueError: pass
        if s.safe.state == 'STOPPED' or s.sr['key'] not in (None, (m.t0, m.k)): s.sr = s._sr0(None)
        if s.safe.state == 'STOPPED' or s.rr['key'] not in (None, (m.t0, m.k)): s.rr = s._rr0(None)      # (T82)下ろし直しも同じ      # (T69)止まった・新しい回・別の手: 探しの段を idle に戻す
        if m.phase != 'running' or m.mode not in ('one', 'seven', 'seven_auto') or m.k >= len(m.moves) or s.present is None or s.safe.state != 'MOVING': s.pl['place'] = False; s.rr = s._rr0(None); s._hv_end(); s._pb_end(); return
        key = (m.t0, m.k)
        if s.pl.get('key') != key: s.pl = dict(key=key, checked=False, entered=False, hold_end=0.0, place=False)
        mv = m.moves[m.k]; p = s.present; z = lift.hand_z(p)
        if m.held and not s.pl['checked'] and z > lift.Z_CLEAR:
            s.pl['checked'] = True; r = s.grip_range.get(mv['piece'])
            v = sorted(x for _, x in s.safe.grip) or [p[5]]; g = v[len(v) // 2]
            if r and not r[0] <= g <= r[1]: s.safe.stop(f'つかめていない(握り {g:.1f}°、範囲 {r[0]:g}〜{r[1]:g}°)', p); s.pl['place'] = False; return
        place = m.held and s.pl['checked'] and (z < lift.Z_CLEAR or s.rr['phase'] in RR_BUSY or s.sr['phase'] in SR_BUSY or (s.pb['phase'] in PB_BUSY and s.pb['key'] == key)) and abs(p[0] + mv['dst']) < 20      # (T88)下ろし直しの間は、見かけの高さが Z_CLEAR を越えても、置く間のまま(越えると状態が消え、方策が動き出した)      # 土台の角度は、棒の角度と符号が逆
        if place and not s.pl['entered']: s.pl['entered'], s.pl['hold_end'] = True, now + s.hold_s
        if place and s.pl.get('g0') is None: s.pl['g0'] = float(p[5])      # 置く間に入った時の握り(T62)
        if place and s.pl.get('gc0') is None: s.pl['gc0'] = float(s.safe.cmd[5])      # (T74)置く間に入った時のハンドの指令
        if place and s.pl.get('z_enter') is None: s.pl['z_enter'] = s._zact(p)      # (T82)置く間に入った時の、実際の手先の高さ[mm]
        s.pl['place'] = place
        if not place: s.rr = s._rr0(None); s._hv_end(); s._pb_end(); return
        if s.desc_rate > 0: s.safe.place_rate = s.desc_rate
        c = s.safe.cfg; ld = (s.tel.get('load') or [None] * 6)[1]; d = s.safe.cmd[1] - p[1]; s.pgd = gd = p[5] - s.pl['g0']
        gj = s.grip_jump > 0 and s.safe.cmd[5] < s.pl['g0'] - GJ_REL and abs(gd) >= s.grip_jump      # (T62)コマが手の中で回った・ずれた。放し始め(指令が開く側)では見ない
        rel = s.pl.get('gc0') is not None and s.safe.cmd[5] > s.pl['gc0'] + GJ_REL      # (T74)方策が指を開き始めた(放し始め): ハンドの指令が、置く間に入った時より 3° 以上開く側。012657 では −9 → 29°
        if ld is not None: s.pl.setdefault('lds', []).append((now, ld))      # (T79)直近 0.5 秒の肩の負荷
        s.pl['lds'] = [v for v in s.pl.get('lds', []) if now - v[0] <= 0.5]
        if rel and not s.pl.get('gdone'):      # (T79)放し始めの最初の周期に 1 回だけ。直近 0.25 秒の負荷の平均 m(2 点未満なら出さない)
            s.pl['gdone'] = True; v = [x for t, x in s.pl['lds'] if now - t <= 0.25]; m_ = sum(v) / len(v) if len(v) >= 2 else None; s.pl['ld_rel'] = m_
            if m_ is not None and s.sr['phase'] in SR_BUSY: s.pl['guard'] = 'skip'      # 探しの途中の段は判断しない
            elif m_ is not None and s.release_guard:
                if m_ >= s.release_guard_load: s.pl['guard'] = 'ok'
                elif min(s.release_retry_max, len(s.release_retry_by_k.get(s.model.k + 1, s.release_retry_dirs))) > 0 and s.pl.get('z_enter') is not None:      # (T82)止める代わりに、握ったまま上げて、ずらして下ろし直す
                    if s._retry_start(now, p, key, m_): s.pl['guard'] = 'retry'
                    else: return s._guard_stop(p, f'{s.model.k + 1} 手目: 放す前の確かめ(肩の負荷 {m_:+.1f} %、線 {s.release_guard_load:g} %)。下ろし直しで上げきった指令が、解けない・関節の範囲の外になる(上げる量が大きすぎる)。放さずに上げて止めた')
                else: return s._guard_stop(p, f'{s.model.k + 1} 手目: 放す前の確かめ(肩の負荷 {m_:+.1f} %、線 {s.release_guard_load:g} %。棒の先に乗っている・押されたまま)。放さずに上げて止めた')
        s._hover_cam(now, key)      # (T89)待つ間の補正
        s._hover_probe(now, key)      # (T100)試し A(待つ間の補正のあと)
        rr_busy = s.rr['phase'] in RR_BUSY
        if rr_busy:      # (T82)下ろし直しの間: ハンドは gc0 より開かせない。探しの新しい始まりは出さない(当たりは下ろし直しの中で見る)
            s._hold_hand(); rw = s._retry(now, p, ld, d)
            if rw: return s._guard_stop(p, rw)
        sw = '' if rr_busy else s._search(now, p, ld, key, d, rel or s.rr['phase'] == 'done')
        why = (f'置く間の当たり(肩の負荷 {ld:.0f} %)' if c.place_load_pct > 0 and ld is not None and ld < -c.place_load_pct else
               f'置く間の当たり(肩の指令 − 実際 {d:.1f}°)' if c.place_follow_deg > 0 and d < -c.place_follow_deg and s.sr['phase'] not in SR_BUSY and not (s.search_follow > 0 and s.rr['phase'] in RR_BUSY) and s.rr['phase'] not in ('up', 'look', 'move') else      # (T88)上げる間の指令の先走り(上げる向きの遅れ。5 % の周期で −3.5°)は当たりでない
                     # (T69)探す間は追従の止まりを見ない。(T82)下ろし直しの間も、search_follow_deg があれば自分で見る
               f'置く間の当たり(握りの変わり {gd:+.1f}°、閾値 {s.grip_jump:g}°)' if gj else sw)
        if why:
            try: goal = lift.up(p, c.place_backoff_mm / 1000)
            except ValueError: goal = p
            s.safe.back_off(goal, why, p); s.pl['place'] = False
    def _guard_stop(s, p, why):
        """(T79・T82)放さずに上げて止める。ハンドの指令を gc0 に戻し(開き始めの分を閉じる側へ)、上げる間にコマを落とさない"""
        try: goal = lift.up(p, s.safe.cfg.place_backoff_mm / 1000)
        except ValueError: goal = p
        s.safe.back_off(goal, why, p); gc0 = s.pl['gc0']; s.pl['guard'] = 'stop'
        s.safe.cmd[5] = min(s.safe.cmd[5], gc0)      # 開き始めの 3° 分を閉じる側へ戻す
        if s.safe.backoff: s.safe.backoff[5] = min(s.safe.backoff[5], gc0)
        s.pl['place'] = False
    def _zact(s, p):
        """実際の手先の高さ[mm](腕で読んだ角度から。見かけの p には cmo が入っていない)"""
        try: return lift.hand_z(s.up(p)) * 1000
        except ValueError: return lift.hand_z(p) * 1000 + s.cmo[2] * 1000
    def _hold_hand(s):
        """(T82)下ろし直しの間、ハンドの指令・目標を gc0(置く間に入った時の指令)より開く側へ出さない"""
        gc0 = s.pl['gc0']; s.safe.cmd[5] = min(s.safe.cmd[5], gc0)
        if s.safe.target is not None: s.safe.target[5] = min(s.safe.target[5], gc0)
    def _retry_start(s, now, p, key, m_):
        """(T82・T88)放す前の確かめで止める判断になった周期。下ろし直しの状態を作り、up へ。
        (T88)上げ下げは、cmo の高さでなく、指令の関節の角度を垂直の道(lift.up(指令, dz))で動かす。cmo は横(dt)のずらしだけ。
        cmo で 60〜130 mm 上げると、up() の 65° の検査・down() の収束(12 回)・見かけの高さの Z_CLEAR 越えで、始められない・追従で止まる・状態が消える(20:03・19:59・19:54 の 3 回)"""
        zp = s._zact(p); b = list(s.cmo); cmd = list(s.safe.cmd)
        try: zc0 = lift.hand_z(s.up(cmd)) * 1000      # 指令の手先の高さ(実際の高さの座標。cmo・z_lift 込み)
        except ValueError: return False
        dzm = max(0.0, s.pl['z_enter'] + RR_UP_MARGIN - zc0)
        try: u = lift.up(cmd, dzm / 1000)      # 上げきった指令の角度が、関節の範囲の内か
        except ValueError: return False
        lim = s.safe.limits()
        if any(not lim[k][0] <= u[k] <= lim[k][1] for k in range(5)): return False
        mv = s.model.moves[s.model.k]; sign = s.release_retry_cam_sign.get(int(mv['dst']), 0); live_ok = s.cam_watch and bool(s.dir) and s.cc.th is not None
        cam = s.release_retry_cam and sign != 0 and (live_ok or s.ca['hover']['key'] == key)
        hv = s.ca['hover']['vals'] if s.ca['hover']['key'] == key and len(s.ca['hover']['vals']) >= RR_E_N else []
        dirs = s.release_retry_by_k.get(s.model.k + 1)      # (T105)手ごとの並びがあれば、画像の e は使わない
        if dirs is not None: cam = False
        else: dirs = s.release_retry_dirs
        n_ = s.release_retry_max if cam else min(s.release_retry_max, len(dirs))
        s.rr = dict(s._rr0(key), phase='up', n=1, i=0, t0=now, b=b, zu=b[2], dirs=list(dirs), nmax=n_, cam=cam, live=cam and live_ok, sign=sign, e_hover=(sorted(hv)[len(hv) // 2] if hv else None), m=None, m0=m_, zp0=zp, p0=cmd, dz=0.0, dzm=dzm)
        if s.safe.target is not None: s.safe.target = list(s.safe.cmd)      # 方策の目標(開く側)を捨てる。腕の 5 関節は今の指令のまま、ここから指令を動かす
        s._hold_hand(); return True
    def _rr_dz(s, target, max_step=None): return s._dz_step(s.rr, target, max_step)
    def _dz_step(s, box, target, max_step=None):
        """(T88・T90)高さ dz[mm](box['p0'] = 始めの指令からの垂直の上げ。負なら下げ)を target へ動かし、指令の関節 cmd[:5] = lift.up(p0, dz)(範囲内に切る)、target = cmd。
        1 周期の動きは、関節の速さの上限(release_retry_joint_rate_deg_s / hz)と max_step(RR_DZ_STEP か指定)の内。着いたら True。下ろし直し(rr)と探し(sr)が使う"""
        dz = box['dz']; cap = RR_DZ_STEP if max_step is None else max_step; want = max(-cap, min(cap, target - dz)); cur = s.safe.cmd[:5]; lim = s.release_retry_joint_rate / s.hz
        if abs(want) > 1e-12:
            q = lift.up(box['p0'], (dz + want) / 1000); m = max(abs(a - b) for a, b in zip(q[:5], cur))
            if m > lim: want *= lim / m
        dz += want; q = lift.up(box['p0'], dz / 1000); lm = s.safe.limits()
        s.safe.cmd[:5] = [max(lm[k][0], min(lm[k][1], q[k])) for k in range(5)]; box['dz'] = dz
        if s.safe.target is not None: s.safe.target = list(s.safe.cmd)
        return abs(target - dz) < 1e-9
    def _retry_plan(s, e_live):
        """(T85)この回のずらし rr['v'] = (奥行き 0, 横 dt[mm]) を決める。e_live = 上で止まったときの画像の e(なければ None)。
        1 回目: |e_live| ≥ 2 mm なら dt = −符号 × e_live(src 'live')/ そうでなければ待つ間の e(hover)が |e| ≥ 2 mm なら同じ式(src 'hover')/ どちらも無ければ今までの並び(default)。
        2 回目以後: 前のずらしの位置の e_live の残りを足す(live)。無ければ hover の向きへ 4 mm × 回数、それも無ければ並び。dt の合計は ±RR_CAM_MAX mm"""
        rr = s.rr; i = rr['i']; sg = rr['sign']; dirs = rr['dirs']; dflt = dirs[min(i, len(dirs) - 1)] if dirs else (0.0, 0.0)
        bs = s.cam_e_base.get(s.model.k + 1, 0.0)      # (T86)生の e でなく、同じ手 k の基準 cam_e_base_mm との差 Δ を使う(右の台座は基準が +12〜+23 mm。155320 の 7 手目は e +4.1・基準 +22.6 で Δ −18.5)。基準が無ければ 0(生の e)
        eh = None if rr['e_hover'] is None else rr['e_hover'] - bs
        if e_live is not None: e_live = e_live - bs
        clip = lambda x: max(-RR_CAM_MAX, min(RR_CAM_MAX, x))
        if rr['cam'] and e_live is not None and (i > 0 or abs(e_live) >= RR_E_MIN): tot, src, e = clip((rr['dt_tot'] if i > 0 else 0.0) - sg * e_live), 'live', e_live; v = (0.0, tot)
        elif rr['cam'] and eh is not None and abs(eh) >= RR_E_MIN: k = -sg * (1 if eh > 0 else -1); tot, src, e = clip(4.0 * (i + 1) * k) if i > 0 else clip(-sg * eh), 'hover', eh; v = (0.0, tot)
        else: v = dflt; src, e = 'default', None
        rr.update(v=v, dt_tot=v[1], e_src=src, e=e)
    def _retry_next(s, why):
        """今の向きがだめだった。次の向きへ(up から)。尽きたら失敗の理由の文を返す"""
        rr = s.rr
        if rr['n'] >= rr['nmax']: rr['phase'] = 'fail'; return f'{s.model.k + 1} 手目: 放す前の確かめ(肩の負荷 {rr["m0"]:+.1f} %、線 {s.release_guard_load:g} %)。下ろし直し {rr["n"]} 回でも{why}。放さずに上げて止めた'
        rr.update(phase='up', n=rr['n'] + 1, i=rr['n'], ht=None, ta=None, tu=None, zs=None, zst=None, tc=None, m=None, tl=None, tlw=None); return ''
    def _retry(s, now, p, ld, d):
        """(T82)放す前の確かめで止める判断になった手を、握ったまま上げ、ずらし、下ろし直して、もう一度確かめる。止める理由の文を返す(なければ '')。
        phase: up(実際の手先を z_enter まで。奥行き・横は動かさない)→ move(上で、向きの分だけ横へ)→ lower(止めた時の高さまで下ろす。8 mm 手前から search_rate_mm_s)
        → check(0.25 秒の負荷の平均 m ≥ 線 なら done = 方策が放す。小さければ次の向きの up へ。向きが尽きたら fail)。lower の当たりは search_load_pct・search_follow_deg で見る"""
        rr = s.rr; c = s.cmo; b = rr['b']; ph = rr['phase']; zp = s._zact(p)
        if now - rr['t0'] > RR_MAX_S: rr['phase'] = 'fail'; return f'{s.model.k + 1} 手目: 下ろし直しが終わらない({RR_MAX_S:g} 秒、下ろし直し {rr["n"]} 回)'
        if ph == 'up':
            arrived = s._rr_dz(rr['dzm'])      # (T88)指令の関節で上げる(cmo ではない)
            if rr['zs'] is None or abs(zp - rr['zs']) >= RR_UP_MOVE: rr['zs'], rr['zst'] = zp, now      # 実際の手先が動いていない時間(0.5 mm 以上動いたら数え直す)
            if arrived and rr['tu'] is None: rr['tu'] = now
            if arrived:      # 棒の先より上へ着くまで、横へは動かさない
                got, plan = zp - rr['zp0'], max(s.pl['z_enter'] - rr['zp0'], 0.0); near = zp >= s.pl['z_enter'] - RR_UP_NEAR or got >= RR_UP_FRAC * plan      # 待つときのコマの底と棒の先の隙間は約 15 mm。z_enter − 10 mm でも棒の先より上
                if zp >= s.pl['z_enter'] - 3.0 or (near and now - rr['zst'] >= RR_STILL) or (near and now - rr['tu'] > RR_UP_MAX):      # (T82b・T85)指令は着いたが、重さで実際が 3 mm 以上下にとどまる(143440 の 7 手目 3.5 mm、155320 の 7 手目は上げる量の 76 %)。止まって、近ければ進む
                    if rr['live']: rr.update(phase='look', tl=now, tlw=time.time())      # (T85)画像の e を見る(0.3 秒落ち着かせ、そのあとの値)
                    else: s._retry_plan(None); rr['phase'] = 'move'
                elif now - rr['tu'] > RR_UP_MAX: rr['phase'] = 'fail'; return f'{s.model.k + 1} 手目: 下ろし直しで手が上がらない(指令は着いたが、実際は {got:.1f} mm しか上がらない。必要 {plan:.1f} mm の {int(100 * RR_UP_FRAC)} % 未満で、z_enter − {RR_UP_NEAR:g} mm にも届かない。{RR_UP_MAX:g} 秒待った)'
        elif ph == 'look':      # (T85)上で止まったまま、0.3 秒落ち着かせ、そのあとの値(画像の古さ ≤ 0.3 秒、3 個以上)の中央値 e でずらしを決める
            if now - rr['tl'] >= RR_LOOK_S:
                v = sorted(x[2] for x in s.ca['wlog'] if x[0] >= rr['tlw'] + RR_LOOK_SETTLE and x[1] <= RR_E_AGE)
                s._retry_plan(v[len(v) // 2] if len(v) >= RR_E_N else None); rr['phase'] = 'move'
        elif ph == 'move':
            v = rr['v']
            if s._cm_toward([b[0] + v[0] / 1000, b[1] + v[1] / 1000, b[2]]): rr.update(phase='lower', ht=None, ta=None, zs=zp, zst=now)      # (T88)cmo は横だけ。高さは dz
        elif ph == 'lower':
            if s.search_load and ld is not None and ld < -s.search_load: rr['ht'] = now if rr['ht'] is None else rr['ht']
            else: rr['ht'] = None
            fh = s.search_follow > 0 and d < -s.search_follow and ld is not None and ld < 0
            if fh or (rr['ht'] is not None and now - rr['ht'] >= s.search_hit_s): return s._retry_next('当たった')      # 下ろす途中の当たり → 次の向きへ
            if rr['dz'] > RR_SLOW + 1e-9: s._rr_dz(RR_SLOW)
            elif rr['dz'] > 1e-9: s._rr_dz(0.0, s.search_rate / s.hz)
            elif rr['ta'] is None: rr['ta'] = now
            if abs(zp - rr['zs']) >= 0.3: rr['zs'], rr['zst'] = zp, now
            if (rr['ta'] is not None and now - rr['ta'] > SR_WAIT) or (rr['dz'] <= RR_SLOW + 1e-9 and now - rr['zst'] > RR_STILL): rr.update(phase='check', tc=now)      # 指令が下りきって待った / 実際が止まった
        elif ph == 'check':
            v = [x for t_, x in s.pl['lds'] if now - t_ <= 0.25]
            if len(v) >= 2: rr['m'] = m_ = sum(v) / len(v)
            elif now - rr['tc'] > 1.0: rr['phase'] = 'fail'; return f'{s.model.k + 1} 手目: 下ろし直したあとの負荷が読めない'
            else: return ''
            if m_ >= s.release_guard_load: rr['phase'] = 'done'      # 着いた: ハンドの押さえを外し、方策が放す
            else: return s._retry_next(f'肩の負荷 {m_:+.1f} %')
        return ''
    def _search(s, now, p, ld, key, d=0.0, rel=False):
        """(T66)置く間に肩の負荷が search_load_pct を押す向きに越えたら、下ろすのを止め、手を search_lift_mm 上げ、search_dirs_mm を 1 つずつ試す。
        phase: idle → up → home → move → lower →(通った)ret → pass / (また当たった)up → … / 尽きたら fail。cmo の道(T38・T65 と同じ)。止まる理由の文を返す(なければ '')"""
        if not s.search_load or not s.search_dirs: return ''
        if s.sr['key'] != key: s.sr = s._sr0(key)
        sr = s.sr; ph = sr['phase']; c = s.cmo
        if ph == 'fail': return ''
        if ph in ('idle', 'lower', 'pass') and ld is not None and ld < -s.search_load: sr['ht'] = now if sr['ht'] is None else sr['ht']      # (T67)負荷が search_hit_s 続けて越えたときだけ当たり
        else: sr['ht'] = None
        fh = s.search_follow > 0 and ph in ('idle', 'lower', 'pass') and d < -s.search_follow and ld is not None and ld < 0      # (T69)肩の指令 − 実際 が search_follow_deg を越えたら、待たずに当たり。(T74)負荷が押す向き(負)のときだけ(引き上げの遅れを当たりと取り違えない。012657 回 3 の 6 手目)
        hit = fh or (sr['ht'] is not None and now - sr['ht'] >= s.search_hit_s)
        if rel and ph in ('idle', 'pass'): hit = False      # (T74)放し始めたあとは、新しい探しを始めない(コマはもう手を離れている)
        try: zp = lift.hand_z(s.up(p)) * 1000      # 実際の手先の高さ(腕で読んだ角度から。見かけの p には cmo が入っていない)
        except ValueError: zp = lift.hand_z(p) * 1000 + c[2] * 1000
        try: zc = lift.hand_z(s.up([x + y for x, y in zip(s.safe.cmd, s.assist.bias)] + [s.safe.cmd[5]])) * 1000      # (T68)腕へ送る指令の手先の高さ(cmo・assist の補正を含む)
        except (ValueError, TypeError): zc = None
        if ph in ('idle', 'pass'):
            if not hit: return ''
            e = (zc - zp) if zc is not None else 0.0      # (T68)指令 − 実際(ふつう負 = 指令が先走って下)
            if ph == 'idle':
                d = p[0] - s.safe.cmd[0]; m_ = s.model; o = list(s.search_dirs_by.get(int(m_.moves[m_.k]['dst']), s.search_dirs) if m_.k < len(m_.moves) and s.search_dirs_by.get(int(m_.moves[m_.k]['dst'])) else s.search_dirs)      # (T87)台座ごとの並び
                if s.search_pan_first and abs(d) >= 0.25:
                    pref = -1 if d > 0 else 1; o.sort(key=lambda v: 0 if v[1] * pref > 0 else (1 if v[1] == 0 else 2))
                sr.update(phase='up', t0=now, t=now, b=list(c), order=o, i=0, zh=zp, ht=None, e=e, rl=0.0, nl=True, cu=False, p0=list(s.safe.cmd), dz=0.0, cs=dict(src='', e=None, delta=None, dt=None, dr=None)); sr['b'][2] += -e / 1000; s.up_lim = max(s.up_lim, SR_UP_LIM)      # (T90)基準 b[2](指令の先走り |e|)が大きく、左の dr −12 と重なっても 25° を越えない余裕(基準 25 mm・dr −12 で 26.9°)
            else: sr.update(phase='up', zh=zp, ht=None, dr=0.0, dt=0.0, e=e, rl=max(0.0, -e), nl=not sr['cu'], p0=list(s.safe.cmd), dz=0.0, cs=dict(src='', e=None, delta=None, dt=None, dr=None))      # (T87)画像のずらしを試したあとは、再当たりで見直さず並びへ(nl = 偽)。(T86)通ったあと、また当たった: 指令が先走った分 −e は、この回の up にだけ足す(基準 b[2] には足さない。前は毎回足して 0 → 10 → 21 → 33 mm と積み上がった)
            ph = 'up'
        b = sr['b']; dzt = s.search_lift + sr['rl']; zu = b[2] + dzt / 1000      # (T90)cmo の高さは基準 b[2] だけ。上げ下げ dz は指令の関節で(p0 からの垂直)
        if ph == 'pass': return ''
        if now - sr['t0'] > s.search_max_s: sr['phase'] = 'fail'; return f'探しても入らない({s.search_max_s:g} 秒)'
        if zu * 1000 > SR_CMO_MAX + 1e-6: sr['phase'] = 'fail'; return f'{s.model.k + 1} 手目: 探しても入らない(手を上げる量 {zu * 1000:.0f} mm が上限 {SR_CMO_MAX:g} mm を越える。これ以上は up() の 25° の検査・腕の動きの限度に近い)'      # (T86)
        if ph == 'up':
            if s._cm_toward([c[0], c[1], b[2]]) & s._dz_step(sr, dzt):
                go = sr['nl'] and s._sr_cam_ok(); sr['nl'] = False
                if go: sr.update(phase='look', tl=now, tlw=time.time())      # (T86)新しい当たりのあと、上で止まって、画像の e を見る(次の向きを試すための up では見ない)
                else: sr['phase'] = 'home'
        elif ph == 'look':
            if now - sr['tl'] >= SR_LOOK_S: s._sr_plan(); sr['phase'] = 'home'
        elif ph == 'home':
            s._dz_step(sr, dzt)
            if s._cm_toward([b[0], b[1], b[2]]):
                if sr['i'] >= len(sr['order']): sr['phase'] = 'fail'; return f'探しても入らない({len(sr["order"])} 向き)'
                sr['phase'] = 'move'
        elif ph == 'move':
            v = sr['order'][sr['i']]
            s._dz_step(sr, dzt)
            if s._cm_toward([b[0] + v[0] / 1000, b[1] + v[1] / 1000, b[2]]): sr.update(phase='lower', dr=v[0], dt=v[1], i=sr['i'] + 1, ht=None, ta=None, zl=zp)
        elif ph == 'lower':
            if hit or (sr['ta'] is not None and now - sr['ta'] > SR_WAIT): sr.update(phase='up', dr=0.0, dt=0.0, ta=None, ht=None)      # 当たった / 指令が下りきっても実際が下りない
            elif zp <= sr['zl'] - s.search_probe and not fh and not (ld is not None and ld < -s.search_load): sr['phase'] = 'ret'      # (T68)通った = この向きの下ろし始めの実際の高さから probe 下り、負荷も越えていない
            else:
                gap = (zc - (sr['zh'] - s.search_probe - 1.0)) if zc is not None else 0.0      # (T68)指令の手先を zh − probe − 1 mm まで下ろす
                if gap > 1e-6: s._dz_step(sr, sr['dz'] - min(gap, s.search_rate / s.hz), s.search_rate / s.hz)      # (T90)指令の関節で下ろす
                elif sr['ta'] is None: sr['ta'] = now
        elif ph == 'ret':
            if s._cm_toward([c[0], c[1], b[2]]) & s._dz_step(sr, 0.0): sr['phase'] = 'pass'
        return ''
    def _hv_end(s):
        if s.hv['phase'] in HV_BUSY: s.hv['phase'] = 'done'
    def _hv_cols(s):
        m = s.model; h = s.hv
        return (h['e'], h['delta'], h['dt'], h['after'], h['dep'], h['dr'], h['dep_after']) if h['key'] == (m.t0, m.k) and h['phase'] != 'idle' else (None,) * 7
    def _hover_cam(s, now, key):
        """(T89)待つ間の補正。置く間に入って HV_WAIT 秒たったら、HV_MEAS 秒の画像の e(古さ ≤ 0.3 秒、3 個以上)の中央値と、同じ手 k の基準 cam_e_base_mm との差 Δ を出す。
        |Δ| ≥ hover_cam_line_mm なら、cmo の横を dt = −Δ / 利得(利得は dt + 1 mm あたりの e の変わり、符号つき。上限 ±RR_CAM_MAX)へ、cm_rate でゆっくりずらし、HV_SETTLE 秒おいて、Δ を測り直して記録する(1 回だけ)。
        その間は方策の時計を止める(place_pause = 'hold')。真ん中・左(利得 0)・基準なし・画像なしは何もしない。ずらした横は、探し・下ろし直しの基準 b になる"""
        m = s.model; hv = s.hv; c = s.cmo
        if hv['key'] != key: hv = s.hv = s._hv0(key)
        if hv['phase'] in ('done', 'off'): return
        k = m.k + 1; g = s.hover_cam_gain.get(int(m.moves[m.k]['dst']), 0.0) if m.k < len(m.moves) else 0.0; he = s.pl.get('hold_end')
        if hv['phase'] == 'idle':
            on = bool(s.hover_cam and g and k in s.cam_e_base and s.cam_watch and s.dir and s.cc.th is not None)
            if not ((on or s._go_on(key) or s._top_on(k)) and he is not None): hv['phase'] = 'off'; return      # (T100)試し B だけの手も、同じ段で寄せる
            if now >= he - s.hold_s + HV_WAIT: hv.update(phase='m1', t=now, tw=time.time(), t0=he - s.hold_s, on=on)
            return
        if now - hv['t0'] > HV_MAX_S: hv['phase'] = 'done'; return
        med = lambda i=2: (lambda v: v[len(v) // 2] if len(v) >= RR_E_N else None)(sorted(x[i] for x in s.ca['wlog'] if x[0] >= hv['tw'] and x[1] <= RR_E_AGE and len(x) > i and x[i] is not None))
        if hv['phase'] == 'm1':
            if now - hv['t'] >= HV_MEAS:
                if hv['on']:
                    e = med(); dp = med(3); hv.update(dep=dp)
                    if e is not None:
                        dl = e - s.cam_e_base[k]; hv.update(e=e, delta=dl); ln, tg = s._hv_line(k)
                        if abs(dl) >= ln: hv['dt'] = max(-RR_CAM_MAX, min(RR_CAM_MAX, -(dl - (tg if dl > 0 else -tg)) / g))      # (T92)Δ を 0 でなく、寄せる先(+側なら +tg、−側なら −tg)へ
                    dd = s.hover_cam_dep_by_k.get(k)
                    if dd and dp is not None and dp < dd[1]: hv['dr'] = max(-RR_CAM_MAX, min(RR_CAM_MAX, (dp - dd[0]) / HV_DEP_GAIN_ABS))      # (T94)外へ寄っている(dep が小さい)→ 内へ(dr −)
                gdr = s._go_dr(key)      # (T100)試し B: つかんだずれ D が線以下なら、内へ(dr −)|D| × 利得(上限 grip_offset_max_mm)。奥行きの補正と足して ±GO_SUM_MAX
                if gdr:      # (T101)試し B で奥行きを寄せる手は、待つ間の横の補正(T92)と奥行き dep の補正(T94)をしない。右の台座の e は奥行き dr 1 mm で約 +0.9 mm 動く(試し A、121315)ので、横も寄せると寄せすぎる。dep は試し A で寄せる向きと合わなかった
                    hv['skip'] = 'grip'; hv['dt'] = None; tot = max(-GO_SUM_MAX, min(GO_SUM_MAX, gdr)); hv['gdr'] = tot; hv['dr'] = tot
                tp = s.hover_top_by_k.get(k) if s._top_on(k) else None
                if tp:      # (T109)上の口のずれ e_top で奥行きを手前へ。試し B・dep の補正より先に決めた量があれば足して ±GO_SUM_MAX
                    et = med(5); hv['top'] = et
                    if et is not None and et - tp[0] > HV_TOP_DEAD:
                        tdr = -min(tp[2], (et - tp[0]) / tp[1]); tot = max(-GO_SUM_MAX, min(GO_SUM_MAX, (hv['dr'] or 0.0) + tdr)); hv['tdr'] = tot - (hv['dr'] or 0.0); hv['dr'] = tot
                    try: s._event('上の口で寄せる', f'{k} 手目 口のずれ ' + ('測れない' if et is None else f'{et:+.2f} mm(目標 {tp[0]:+.1f}、係数 {tp[1]:g})→ ' + (f'手前へ {-hv["tdr"]:.1f} mm' if hv['tdr'] else '寄せない')))
                    except Exception: pass
                if hv['dt'] is None and hv['dr'] is None: hv['phase'] = 'done'; return
                hv.update(b0=c[0], b1=c[1], phase='shift')
        elif hv['phase'] == 'shift':      # (T110)段に分けて動かす: 今の段の先 sub へ着いたら HV_STEP_PAUSE 秒止め、次の段へ。最後の段に着いたら settle
            fin = [hv['b0'] + (hv['dr'] or 0.0) / 1000, hv['b1'] + (hv['dt'] or 0.0) / 1000]
            if hv.get('sub') is None:
                if hv.get('tp') is not None and now - hv['tp'] < HV_STEP_PAUSE: return
                st = HV_STEP_MM / 1000; hv['sub'] = [c[i] + max(-st, min(st, fin[i] - c[i])) for i in range(2)]
            if s._cm_toward([hv['sub'][0], hv['sub'][1], c[2]]):
                last = all(abs(hv['sub'][i] - fin[i]) < 1e-9 for i in range(2)); hv.update(sub=None, tp=now)
                if last: hv.update(phase='settle', t=now)
        elif hv['phase'] == 'settle':
            if now - hv['t'] >= HV_SETTLE: hv.update(phase='m2', t=now, tw=time.time())
        elif hv['phase'] == 'm2':
            if now - hv['t'] >= HV_MEAS:
                e2 = med(); d2 = med(3)
                if e2 is not None and hv['dt'] is not None: hv['after'] = e2 - s.cam_e_base[k]
                if d2 is not None and hv['dr'] is not None: hv['dep_after'] = d2
                if hv['tdr']: hv['top_after'] = med(5)      # (T109)寄せた後の口のずれ
                hv['phase'] = 'done'
    def _top_on(s, k):
        """(T109)手 k で、上の口のずれで奥行きを寄せるか(設定・上の口を測る手・置く間の測りが動いている)"""
        return bool(k in s.hover_top_by_k and k in s.top_k and s.cam_watch and s.dir and s.cc.th is not None)
    def _hv_line(s, k):
        """(T92)手 k の待つ間の補正の [線 mm, 寄せる先の Δ mm]。hover_cam_by_k に無ければ [hover_cam_line_mm, 0]"""
        return s.hover_cam_by_k.get(k, (s.hover_cam_line, 0.0))
    def _go_on(s, key):
        """(T100)この手で試し B が働くか(オン・対象の手・この手でつかんだずれを測りにいった)"""
        m = s.model; return bool(s.grip_corr and key is not None and (key[1] + 1) in s.grip_k and s.go['key'] == key and s.go['phase'] != 'idle' and m.k < len(m.moves))
    def _go_plan(s):
        """(T100)D から寄せる量[mm](負 = 内へ)。D が無い・線より大(高い型)なら 0"""
        D = s.go['D']
        if D is None or D > s.grip_line: return 0.0
        return -min(abs(D) * s.grip_gain, s.grip_max)
    def _go_dr(s, key): return s._go_plan() if s._go_on(key) and s.go['phase'] == 'done' else 0.0
    def _grip(s, now):
        """(T100)試し B の測り。grip_offset_k の手で、持っている(hold)・土台が元の棒の ±20° 以内・手先(見かけ)が GRIP_Z(150 mm)を初めて越えた時刻を覚え、
        GO_DELAY 秒後に、その時刻に一番近い cam2 の 1 枚で D を測るよう、カメラの糸に頼む(周期では頼む・結果を読むだけ。画像に触らない)。結果は s.go['D'](測れなければ None と理由)"""
        m = s.model
        if not (s.grip_corr and s.dir and s.cc.th is not None) or s.safe.state == 'OFF': return
        if not (m.phase == 'running' and m.mode in ('one', 'seven', 'seven_auto') and m.k < len(m.moves) and s.present is not None): return
        key = (m.t0, m.k); go = s.go
        if go['key'] != key: go = s.go = s._go0(key)
        if (m.k + 1) not in s.grip_k or go['phase'] == 'done': return
        wall = time.time(); mv = m.moves[m.k]
        if go['phase'] == 'idle':
            if s.stage == 'hold' and abs(s.present[0] + mv['src']) < 20 and lift.hand_z(s.present) * 1000 >= CC.GRIP_Z: go.update(phase='wait', t=wall)      # 土台の角度は、棒の角度と符号が逆
        elif go['phase'] == 'wait':
            if wall - go['t'] >= GO_DELAY: s.go_seq += 1; go.update(phase='sent', id=s.go_seq); s.cc.submit_grip(dict(id=s.go_seq, dir=s.dir, piece=mv['piece'], src=int(mv['src']), t=go['t'], now=wall))
        elif go['phase'] == 'sent':
            r = s.cc.take_grip(go['id'])
            if r is None and wall - go['t'] > GO_WAIT: r = dict(D=None, why=f'時間切れ({GO_WAIT:g} 秒)')
            if r is not None:
                go.update(phase='done', D=r.get('D'), why=r.get('why', ''), ms=r.get('ms')); pl = s._go_plan()
                try: s._event('つかんだずれ', f'{m.k + 1} 手目 ' + (f'D {go["D"]:+.2f} mm(線 {s.grip_line:+.1f})→ ' + (f'内へ {-pl:.1f} mm 寄せる' if pl else '寄せない') if go['D'] is not None else f'測れない({go["why"]})') + f' {r.get("ms", "")} ms')
                except Exception: pass
    def _go_cols(s):
        m = s.model; key = (m.t0, m.k); h = s.hv
        return (s.go['D'] if s.go['key'] == key else None, h['gdr'] if h['key'] == key else None)
    def _pb_end(s):
        if s.pb['phase'] in PB_BUSY:
            s.pb['phase'] = 'done'
            if s.pb.get('res'): s._pb_event(s.pb, '(途中で終わった)')      # (T104)途中で終わっても、測れた段は残す
    def _pb_cols(s):
        m = s.model; b = s.pb
        if b['key'] != (m.t0, m.k) or b['phase'] not in PB_BUSY: return (None, None)
        i = min(b['i'], len(s.probe_dr) - 1); return (b['i'] + 1 if b['phase'] != 'back' else 0, s.probe_dr[i] if b['phase'] != 'back' else 0.0)
    def _hover_probe(s, now, key):
        """(T100)試し A: hover_probe_k の手で、待つ間の補正が終わった(か、しない)あと、cmo の奥行きを、その時の位置 b から hover_probe_dr_mm の順に動かし(cm_rate = 毎秒 20 mm)、
        各段で hover_probe_hold_s 秒止める(最初の PB_SETTLE 秒は使わない)。その間の画像の e(横)・dep(奥行き)・θ の中央値を残し、最後は b へ戻してから下ろす(方策の時計はその間止める)。
        高さは変えない(待つ間の高さのまま = 棒の先より上)。結果は events.csv に 1 行"""
        m = s.model; pb = s.pb; c = s.cmo
        if pb['key'] != key: pb = s.pb = s._pb0(key)
        if pb['phase'] in ('done', 'off'): return
        if s.sr['phase'] in SR_BUSY or s.rr['phase'] in RR_BUSY: pb['phase'] = 'done'; return      # 探し・下ろし直しが始まったら、試しはやめる(cmo はそちらが使う)
        if pb['phase'] == 'idle':
            if not (s.hover_probe and (m.k + 1) in s.probe_k and s.cam_watch and s.dir and s.cc.th is not None): pb['phase'] = 'off'; return
            hv = s.hv; he = s.pl.get('hold_end')
            if hv['key'] != key or hv['phase'] in HV_BUSY or he is None or now < he - s.hold_s + HV_WAIT: return
            if hv['phase'] == 'idle': return
            pb.update(phase='move', i=0, t0=now, b=list(c)); return
        if now - pb['t0'] > PB_MAX_S and pb['phase'] != 'back': pb['phase'] = 'back'
        b = pb['b']
        if pb['phase'] == 'move':
            if s._cm_toward([b[0] + s.probe_dr[pb['i']] / 1000, b[1], b[2]]): pb.update(phase='hold', t=now, tw=time.time())
        elif pb['phase'] == 'hold':
            if now - pb['t'] >= s.probe_hold:
                w = [x for x in s.ca['wlog'] if x[0] >= pb['tw'] + PB_SETTLE and x[1] <= RR_E_AGE]
                med = lambda i: (lambda v: v[len(v) // 2] if v else None)(sorted(x[i] for x in w if len(x) > i and x[i] is not None))
                pb['res'].append(dict(dr=s.probe_dr[pb['i']], lat=med(2), dep=med(3), tilt=med(4), top=med(5), n=len(w))); pb['i'] += 1      # (T108)top = 上の口のずれ
                pb['phase'] = 'move' if pb['i'] < len(s.probe_dr) else 'back'
        elif pb['phase'] == 'back':
            if s._cm_toward(b):
                pb['phase'] = 'done'; s._pb_event(pb)
    def _pb_event(s, pb, note=''):
        f = lambda v: '—' if v is None else f'{v:+.2f}'
        try: s._event('試し A', f'{pb["key"][1] + 1} 手目 基準の奥行き {pb["b"][0] * 1000:+.2f} mm。' + ' / '.join(f'dr {r["dr"]:+.1f} mm: 横 e {f(r["lat"])} 奥行き dep {f(r["dep"])} 傾き {f(r["tilt"])} 口 {f(r.get("top"))} n {r["n"]}' for r in pb['res']) + note)
        except Exception: pass
    def _add_msg(s, e):
        """(T86)up() が高さ・ずらしの足しを拒んだときの、止める理由の文。どの段で、cmo(奥行き・横・高さ)がいくつか。arm.write の失敗(USB)とは別"""
        m = s.model; k = f'{m.k + 1} 手目: ' if m.phase == 'running' and m.k < len(m.moves) else ''
        st = [f'{n} {x["phase"]}' for n, x in (('探し', s.sr), ('下ろし直し', s.rr), ('閉じる前の寄せ', s.cm), ('つかみ直し', s.rg)) if x['phase'] not in ('idle', 'ok', 'done', 'keep', 'error', 'pass', 'fail')]
        return f'{k}高さ・ずらしの足しが大きすぎる({"・".join(st) or "段なし"}。cmo 奥行き {s.cmo[0] * 1000:+.1f}・横 {s.cmo[1] * 1000:+.1f}・高さ {s.cmo[2] * 1000:+.1f} mm。{e})。腕は最後に書いた角度のまま止めた(USB の失敗ではない)'
    def _sr_cam_ok(s):
        """(T86・T87)探しの向きを画像で決められる条件: search_cam・cam_watch・記録あり・手の基準 cam_e_base_mm がある・台座の利得 [dt, dr] が 0 でない(真ん中は両方 0 = 並びだけ)"""
        m = s.model
        if not (s.search_cam and s.cam_watch and s.dir and s.cc.th is not None and m.k < len(m.moves)): return False
        return (m.k + 1) in s.cam_e_base and any(s.search_cam_gain.get(int(m.moves[m.k]['dst']), (0.0, 0.0)))
    def _sr_plan(s):
        """(T86・T87)look の終わり: 上で止まったあとの 0.5 秒の画像の e(古さ ≤ 0.3 秒、3 個以上)の中央値と、同じ手 k の基準との差 Δ から、最初に試すずらし
        (dr = 利得 dr × Δ、dt = 利得 dt × Δ、各 ±12 mm)を並びの今の位置に入れる。|Δ| < 2 mm・値が足りないなら入れない(今の並びのまま)。入れたら sr['cu'] = 真(その手の残りの探しは並びへ。再当たりで見直さない)"""
        sr = s.sr; m = s.model; v = sorted(x[2] for x in s.ca['wlog'] if x[0] >= sr['tlw'] + SR_LOOK_SETTLE and x[1] <= RR_E_AGE); cs = dict(src='default', e=None, delta=None, dt=None, dr=None)
        if len(v) >= RR_E_N:
            e = v[len(v) // 2]; dl = e - s.cam_e_base[m.k + 1]; gd, gr = s.search_cam_gain.get(int(m.moves[m.k]['dst']), (0.0, 0.0)); cs.update(e=e, delta=dl)
            if abs(dl) >= RR_E_MIN:
                cl = lambda x: max(-RR_CAM_MAX, min(RR_CAM_MAX, x)); dt, dr = cl(gd * dl), cl(gr * dl); cs.update(src='live', dt=dt, dr=dr); sr['order'].insert(sr['i'], (dr, dt)); sr['cu'] = True
        sr['cs'] = cs
    def _cm_toward(s, tgt):
        """cmo を tgt へ、1 周期あたり cm_rate / hz だけ近づける(各成分とも毎秒 20 mm)。着いたら True"""
        st = s.cm_rate / s.hz
        for i in range(3): s.cmo[i] += max(-st, min(st, tgt[i] - s.cmo[i]))
        return all(abs(tgt[i] - s.cmo[i]) < 1e-9 for i in range(3))
    def _close_move(s, now):
        """(T38)pick_close_move: 閉じる前に手を [dr, dt, dz] へ寄せ、動く指の通り道を変えてから閉じる。仕様 docs/分析/2026-12-15_4手目の台座を制御で止める/結果.md 6.2。
        phase: idle → pre(方策の時計を止めて寄せる)→ close(時計を戻して閉じる。back_deg があれば、そこまで閉じたら)→ back(時計を止め、ハンドの指令をその場の実際に止め、dz だけ 0 へ)→ close2 → keep(持った後は保つ)→ done(Z_CLEAR より上で 0 へ戻した)。
        足し方は up()・down() の cmo。方策の見る角度は変わらない。OFF で 0。STOPPED・走っていない間は保つ(E0・E7 と同じ)"""
        cm = s.cm
        if s.safe.state == 'OFF': s.cmo = [0.0, 0.0, 0.0]; s.cm = dict(phase='idle', key=None, ref=None, t=None, settle=None); return
        if (s.hv['dt'] or s.hv['dr']) and s.hv['key'] == (s.model.t0, s.model.k) and s.pl.get('place'): return
        if s.pb['phase'] in PB_BUSY and s.pb['key'] == (s.model.t0, s.model.k) and s.pl.get('place'): return      # (T100)試し A の間も、置く間は 0 へ戻さない      # (T89)待つ間の補正でずらした横は、置く間は 0 へ戻さない(手先が Z_CLEAR を越えても)。放して上がれば(place が偽)戻る
        if s.sr['phase'] in SR_BUSY and s.sr['key'] == (s.model.t0, s.model.k): return      # (T90)探しの間も、cmo(奥行き・横・高さの基準)を 0 へ戻さない
        if s.rr['phase'] in RR_BUSY: return      # (T88)下ろし直しの間は、手先(見かけ)が Z_CLEAR を越えても、cmo(横のずらし)を 0 へ戻さない
        if not s.pick_close and not any(s.cmo): return
        if s.stage is None: return
        m = s.model
        if m.k >= len(m.moves): return
        key = (m.t0, m.k)
        if cm['key'] != key: cm = s.cm = dict(phase='idle', key=key, ref=None, t=None, settle=None)      # 次の手: idle に戻る(前の手の寄せは、idle のうちに 0 へ戻す)
        p = s.present; z_up = lift.hand_z(p) > lift.Z_CLEAR; ph = cm['phase']; mv = m.moves[m.k]; seven = m.mode in ('seven', 'seven_auto'); cfg = s.pick_close.get(m.k + 1) if seven else None
        def fail(msg): s.safe.stop(msg, p); cm['phase'] = 'error'
        if ph in ('pre', 'back') and abs(s.safe.cmd[0] - p[0]) > CM_PAN_ERR: return fail('閉じる前の寄せで、土台の指令と実際が 2° を越えて離れた')
        if ph == 'idle':
            if any(s.cmo) and z_up: s._cm_toward([0.0, 0.0, 0.0])
            a = m.action
            if cfg is None or s.stage != 'pick' or a is None: return
            cm['ref'] = a[5] if cm['ref'] is None else max(cm['ref'], a[5])
            if abs(p[0] + mv['src']) < 20 and not z_up and a[5] < cm['ref'] - CM_DROP: cm.update(phase='pre', t=now, settle=None, tgt=[cfg['dr'] / 1000, cfg['dt'] / 1000, cfg['dz'] / 1000])
            return
        if ph in ('pre', 'back'):
            if s._cm_toward(cm['tgt']):
                if cm['settle'] is None: cm['settle'] = now
                if now - cm['settle'] >= (CM_SETTLE if ph == 'pre' else CM_BACK_SETTLE): cm.update(phase='close' if ph == 'pre' else 'close2', t=now, settle=None)
            elif now - cm['t'] > CM_TIMEOUT: return fail('閉じる前の寄せが終わらない(1.5 秒)')
            return
        if ph in ('close', 'close2'):
            if s.stage == 'hold' or s.stage == 'done': cm['phase'] = 'keep'; return
            c = s.pick_close.get(m.k + 1)
            if ph == 'close' and c and c['back_deg'] > 0 and p[5] <= c['back_deg']:
                s.safe.cmd[5] = float(p[5]); cm.update(phase='back', t=now, settle=None, tgt=[s.cmo[0], s.cmo[1], 0.0])      # ハンドの指令を、今の実際の値に止める(指令が先に進んで、閉じ続けないように)
            return
        if ph == 'keep':
            if z_up and s._cm_toward([0.0, 0.0, 0.0]): cm['phase'] = 'done'
            return
        if ph == 'done' and any(s.cmo) and z_up: s._cm_toward([0.0, 0.0, 0.0])
    def _regrasp(s, now):
        """(T62)つかみ直し。7 手続けての k 手目で regrasp_g_th_deg[k] があるとき、持った(held)あと、握りが落ち着いた(safe.gripping)最初の周期に g(最近 0.2 s の真ん中)を見る。
        phase: idle → ok(g ≤ 閾値)/ open(方策の時計を止め、腕の 5 関節は止めたまま、ハンドの指令だけ g + RG_OPEN(上限 RG_OPEN_MAX)へ RG_RATE で開く)→ 開いて RG_SETTLE 待つ
        → close(閉じた時の指令 gc へ戻す)→ 落ち着いたら g を見直す(n += 1)→ ok / open(n < regrasp_max)/ error(止まる)。
        手を上げない・横へ動かさない。判定の前に手が RG_RISE より上がっていたら、開かずに止まる。OFF で idle。STOPPED・走っていない間は何もしない"""
        if s.safe.state == 'OFF': s.rg = s._rg0(None); s.sr = s._sr0(None); s.rr = s._rr0(None); return
        if not s.regrasp_th or s.stage is None: return
        m = s.model
        if m.mode not in ('seven', 'seven_auto') or m.k >= len(m.moves): return
        key = (m.t0, m.k); rg = s.rg
        if rg['key'] != key: rg = s.rg = s._rg0(key)
        th = s.regrasp_th.get(m.k + 1); ph = rg['phase']; p = s.present; k = m.k + 1
        if th is None or ph in ('ok', 'error'): return
        def fail(msg): s.safe.stop(msg, p); rg['phase'] = 'error'
        def gmid(): v = sorted(x for _, x in s.safe.grip) or [p[5]]; return v[len(v) // 2]
        if ph == 'idle':
            if s.stage != 'hold' or s.cm['phase'] in ('pre', 'back'): return      # 閉じる前の寄せ(T38)の途中では見ない
            z = lift.hand_z(p); rg['z0'] = z if rg['z0'] is None else rg['z0']
            if not s.safe.gripping(p[5]):
                if z - rg['z0'] > RG_RISE: fail(f'{k} 手目: 握りが落ち着く前に手が上がった(つかみ直しの判定ができない)')
                return
            g = rg['g'] = gmid()
            if g <= th: rg['phase'] = 'ok'; return
            if z - rg['z0'] > RG_RISE or z > lift.Z_CLEAR: return fail(f'{k} 手目: 握り {g:.1f}° > {th:g}° だが、手が上がっていて開けない')
            if rg['n'] >= s.regrasp_max: return fail(f'{k} 手目: 握り {g:.1f}° > {th:g}°(つかみ直し {rg["n"]} 回、上限 {s.regrasp_max})')
            rg.update(phase='open', t=now, settle=None, gc=float(s.safe.cmd[5]), go=min(g + RG_OPEN, RG_OPEN_MAX)); return
        if ph in ('rise', 'lower'):      # (T65)手をずらす。ハンドは開いたまま。cmo は閉じる前の寄せ(T38)と同じ道(down・up)
            if abs(s.safe.cmd[0] - p[0]) > CM_PAN_ERR: return fail(f'{k} 手目: つかみ直しのずらしで、土台の指令と実際が 2° を越えて離れた')
            if now - rg['t'] > RG_TIMEOUT: return fail(f'{k} 手目: つかみ直しのずらしが終わらない({RG_TIMEOUT:g} 秒)')
            if s._cm_toward([rg['b'][0] + rg['sh'][0], rg['b'][1] + rg['sh'][1], rg['b'][2] + (s.regrasp_lift / 1000 if ph == 'rise' else 0.0)]):
                if ph == 'rise': rg.update(phase='lower', t=now)
                else: rg.update(phase='close', t=now, settle=None)
            return
        tgt = rg['go'] if ph == 'open' else rg['gc']; c = s.safe.cmd; st = RG_RATE / s.hz
        c[5] += max(-st, min(st, tgt - c[5]))
        if s.safe.target is not None: s.safe.target[5] = c[5]      # 方策の時計は止まっている(目標 = 指令)。ハンドの目標も合わせ、ほかの関節は動かさない
        if now - rg['t'] > RG_TIMEOUT: return fail(f'{k} 手目: つかみ直しで、ハンドが{"開かない" if ph == "open" else "落ち着かない"}({RG_TIMEOUT:g} 秒)')
        if abs(c[5] - tgt) > 1e-9: return
        if ph == 'open':
            if p[5] < tgt - RG_OPEN_TOL: return
            if rg['settle'] is None: rg['settle'] = now
            if now - rg['settle'] >= RG_SETTLE:
                i = rg['n']
                if i < len(s.regrasp_shift):      # (T65)手を少し上げ、ずらし、下ろしてから閉じる(足し算)
                    sh = s.regrasp_shift[i]; rg.update(phase='rise', t=now, settle=None, b=list(s.cmo), sh=(sh[0] / 1000, sh[1] / 1000)); rg['dr'] += sh[0]; rg['dt'] += sh[1]
                else: rg.update(phase='close', t=now, settle=None)
            return
        if not s.safe.gripping(p[5]): return
        g = rg['g'] = gmid(); rg['n'] += 1
        if g <= th: rg['phase'] = 'ok'
        elif rg['n'] >= s.regrasp_max: fail(f'{k} 手目: つかみ直しても握りが大きい(握り {g:.1f}° > {th:g}°、つかみ直し {rg["n"]} 回)')
        else: rg.update(phase='open', t=now, settle=None, go=min(g + RG_OPEN, RG_OPEN_MAX))
    def place_pause(s, now):
        """方策の時計を止めるか(推論を呼ばない)。'hold' = 置く間に入った直後で止まる、'lag' = 遅くした腕が方策の目標に追いつくのを待つ、'' = 止めない"""
        m = s.model; cur = (m.t0, m.k); mv = s.safe.state == 'MOVING'      # (T69)段の鍵が今の手と同じで、動いている間だけ止める(止まり・次の回で段が残っても止めない)
        if s.cm['phase'] in ('pre', 'back') and mv and s.cm['key'] == cur: return 'hold'      # 閉じる前の寄せの間は、方策の時計を止める(T38)
        if s.rg['phase'] in ('open', 'rise', 'lower', 'close') and mv and s.rg['key'] == cur: return 'hold'
        if s.ca['job'] is not None and mv: return 'cam'      # (T84)カメラの確かめの結果を待つ間は、次の手の方策の時計を止める(上限 CAM_WAIT 秒)
        if s.hv['phase'] in HV_BUSY and mv and s.hv['key'] == cur: return 'hold'      # (T89)待つ間の補正の間も止める
        if s.pb['phase'] in PB_BUSY and mv and s.pb['key'] == cur: return 'hold'      # (T100)試し A の間も止める
        if s.pb['phase'] == 'idle' and s.hover_probe and mv and s.pb['key'] == cur and s.pl.get('place') and (cur[1] + 1) in s.probe_k: return 'hold'      # (T100)試し A を始める前(待つ間の補正の終わり〜次の周期)に方策が動き出さないように
        if s.rr['phase'] in RR_BUSY and mv and s.rr['key'] == cur: return 'hold'      # (T82)下ろし直しの間も止める
        if s.sr['phase'] in SR_BUSY and mv and s.sr['key'] == cur: return 'hold'      # 探す間も止める(T66)      # つかみ直しの間も止める(T62)
        if not s.pl.get('place'): return ''
        if now < s.pl['hold_end']: return 'hold'
        if s.desc_rate > 0 and s.safe.target is not None and max(abs(a - b) for a, b in zip(s.safe.target[:5], s.safe.cmd[:5])) > 1.0: return 'lag'
        return ''
    def pose_moving(s): return s.pose_move is not None
    def _pose_end(s, phase, msg, err=None):
        """姿勢へ移動をやめる。動いていなければ何もしない(「着いた」「止まった」の表示を消さない)"""
        if s.pose_move is None: return
        s.pose.update(phase=phase, msg=msg, stage='', err_deg=err); s.pose_move = None
    def pose_start(s, d):
        """(T24)/v1/pose。{name} か {deg: [6 つ]}(見かけの角度)。今の指令から目標へ、安全な高さまで上げる → 回す → 下ろす、の順にゆっくり動かす(各関節 20°/秒 以下、「ゆっくり」の slow_rate 以下)。
        サーバーが周期ごと(tick)に safe.command で目標を出すので、停止ボタン・当たり・読み取りの古さ・指令の途切れの安全は、そのまま通る。着いたら release して、その姿勢で保持する"""
        now = time.perf_counter()
        if s.model.phase == 'running': raise ValueError('モデルの実行中は、姿勢へ移動できない')
        if s.pose_move is not None: raise ValueError('姿勢へ移動中')
        if s.model.phase in ('ready', 'wait') and s.model.k > 0: raise ValueError('7 手続けての途中では移動できない(次の手が、始めの姿勢から始まらなくなる)')
        if abs(s.dr) > 1e-9 or abs(s.dt) > 1e-9 or abs(s.dpz) > 1e-9: raise ValueError('手のずらし・上げる量が残っている。脱力してから(零点の測り方も狂う)')
        if s.safe.gripping(float(s.present[5])): raise ValueError('コマを握っている。先に放してから(握りの角度が途中で開き、コマを落とす)')      # T24c R1
        gui = d.get('gui', False)
        if not isinstance(gui, bool): raise ValueError('gui は true か false')
        if gui and now - s.t_gui > GUI_LOST: raise ValueError('画面の応答がない')
        if s.safe.state != 'HOLD' or s.safe.cmd is None: raise ValueError('トルクが入って止まっている状態でだけ移動できる' if s.safe.state != 'STOPPED' else f'停止中({s.safe.reason})。停止を解いてから')
        if s.present is None or now - s.t_read > s.safe.cfg.read_stale: raise ValueError('角度が読めない')
        if ('name' in d) == ('deg' in d): raise ValueError('name か deg のどちらか 1 つ')
        if 'name' in d:
            if d['name'] not in s.poses: raise ValueError('その名前の姿勢が無い')
            q1, name = list(s.poses[d['name']]), d['name']
        else: q1, name = Safety._vec(d['deg']), '角度の指定'
        mv = PZ.Move(list(s.safe.cmd), q1, rate=min(PZ.RATE, s.safe.cfg.first_rate), z_safe=s.pose_z, lim=s.safe.limits())
        if not mv.segs: s.pose.update(phase='arrived', name=name, stage='', stage_i=0, n=0, progress=1.0, total_s=0.0, err_deg=0.0, msg='もう着いている'); return
        s.safe.command(list(s.safe.cmd), 'pose', now)      # 先に持ち主になる(次の周期までの間に、別の操作が入らないように)
        gate = sum(x[3] for x in mv.segs[:-1]) if len(mv.segs) > 1 and mv.segs[-1][0] == '下ろす' else None      # 下ろす段の始めの時刻(T24c R2)
        s.pose_move = dict(move=mv, t=0.0, last=now, settle=None, ok_since=None, q1=q1, gui=gui, gate=gate, gate_t=None)
        s.pose.update(phase='moving', name=name, stage=mv.segs[0][0], stage_i=0, n=len(mv.segs), progress=0.0, total_s=round(mv.total, 1), err_deg=None, msg='')
    def _pose_step(s, now):
        """周期ごとに、安全の判断(safe.step)の前に呼ぶ。経路の目標を safe.command で出す(指令を出し続けるので、途切れで止まる安全は効いたまま)。
        止まった・別の操作が入った・書けないときは、そこでやめる(続きは動かさない)。終わりまで出したら、実際の角度が目標に着くのを待ち、着いたら release して保持"""
        m = s.pose_move
        if m is None: return
        if s.safe.state != 'MOVING' or s.safe.owner != 'pose': s._pose_end('stopped', f'止まった({s.safe.reason or s.safe.state})'); return      # 止まった周期の直後に解除されても、続きを動かさない(M1)
        if m['gui'] and now - s.t_gui > GUI_LOST: s.safe.stop('画面の応答がない', s.present); s._pose_end('stopped', '画面の応答がない'); return      # 画面が無いと、スペースキーの停止が効かない(S3)
        if s.present is None: return          # 読めないときは、出さない。safe.step が止める
        try:
            if m['settle'] is None:
                m['t'] += min(max(now - m['last'], 0.0), 0.1)
                if m['gate'] is not None and m['t'] >= m['gate']:      # 下ろす段に入る前: 土台が着くまで、回す段の終わりの目標で待つ(R2)
                    m['t'] = m['gate']; gq = m['move'].at(m['gate'] - 1e-9)[1]
                    if abs(s.present[0] - gq[0]) <= POSE_GATE_TOL: m['gate'] = None
                    else:
                        if m['gate_t'] is None: m['gate_t'] = now
                        if now - m['gate_t'] > POSE_GATE_WAIT: s.safe.stop(f'土台が {POSE_GATE_WAIT:g} 秒で着かない', s.present); s._pose_end('error', f'土台が目標から {abs(s.present[0] - gq[0]):.1f}° 手前のまま。下ろさずに、今の角度で止めた'); return
            m['last'] = now
            name, q, i, done = m['move'].at(m['t']); s.safe.command(q, 'pose', now)
        except ValueError as e: s._pose_end('error', f'出せない: {e}'); return
        s.pose.update(stage=name, stage_i=i, progress=round(min(m['t'] / m['move'].total, 1.0), 3) if m['move'].total else 1.0)
        if not done: return
        err = max(abs(a - b) for a, b in zip(s.present[:5], m['q1'][:5]))      # ハンドは、コマを握ると届かないので見ない
        if m['settle'] is None: m['settle'] = now
        m['ok_since'] = (m['ok_since'] if m['ok_since'] is not None else now) if err <= POSE_TOL else None
        s.pose.update(stage='着くのを待つ', err_deg=round(err, 2))
        if m['ok_since'] is not None and now - m['ok_since'] >= 0.3: s.safe.release('pose'); s._pose_end('arrived', '', round(err, 2))
        elif now - m['settle'] > POSE_WAIT: s.safe.stop(f'{POSE_WAIT:g} 秒で着かない', s.present); s._pose_end('error', f'{POSE_WAIT:g} 秒待っても目標に着かない(最大 {err:.1f}° 手前)。今の角度で止めた(目標のまま押し続けない)', round(err, 2))      # M3
    def pan_zero_save(s, d):
        """(T24)土台の零点を local.toml へ書く。脱力中か、止まっているとき(トルクが入って動かしていない・停止中)だけ。反映(T28): _pan_zero_step。OFF ならすぐ、HOLD ならゆっくり。
        T24b: ファイルの読み書きは鍵の外で行い(ディスクが遅くても制御の周期を止めない)、書けないときは ValueError(409)を返すだけで、腕は止めない(M6)"""
        v = pan_zero_value(d.get('deg'), 'deg')
        with s.lock:
            if s.safe.state == 'MOVING' or s.pose_move is not None or s.model.phase == 'running': raise ValueError('動いている間は保存できない。止めてから')
        try: bak = save_pan_zero(s.kit, v)
        except OSError as e: raise ValueError(f'local.toml に書けない(腕はそのまま): {e}')
        with s.lock: s.pan_zero_saved = round(v, 3); s.calib_bak = os.path.basename(bak) if bak else ''
    def down(s, q):
        """腕で読んだ角度 → 見かけの角度"""
        q = lift.down(q, s.dz + s.dpz + s.cmo[2], s.dr + s.cmo[0])      # cmo = 閉じる前の寄せ [奥行き, 横, 高さ](T38)
        dt = s.dt + s.cmo[1]
        if (dt or s.pan_zero) and q is not None: q = list(q); q[0] -= math.degrees(dt / R_PAN) + s.pan_zero      # 実際の土台 = 見かけ + dt の分 + pan_zero(T24)
        return q
    def up(s, q, lim=None):
        """見かけの角度 → 腕へ送る角度。足したことで 1 関節でも 25° を越えて変わるなら、計算がおかしい(解き違い)ので書かない。
        正しい値でも、デモの全姿勢で z_lift 10 mm だけなら最大 5.9°、ずらし 16.5 mm を足すと 12.5°、上限の 30 mm で 20.1°"""
        u = lift.up(q, s.dz + s.dpz + s.cmo[2], s.dr + s.cmo[0]); dt = s.dt + s.cmo[1]
        if (dt or s.pan_zero) and u is not None: u = list(u); u[0] += math.degrees(dt / R_PAN) + s.pan_zero      # 符号は dt と同じ(右 +)。実際の土台 = 見かけ + dt の分 + pan_zero(T24)
        if q is not None and max(abs(a - b) for a, b in zip(u, q)) > (s.up_lim if lim is None else lim): raise ValueError('高さ・ずらしを足す計算がおかしい')
        return u
    def _loop(s):
        t = time.perf_counter()
        while s.run:
            try: s.tick()
            except Exception as e:                    # 想定外の例外でも止まる側に倒す
                with s.lock: s.err = repr(e); s.safe.stop('制御の例外', None)
            t = max(t + 1 / s.hz, time.perf_counter()); time.sleep(max(0.001, t - time.perf_counter()))
    def episode(s, r, result, note):
        if not s.dir: return
        m = r.moves[r.k]
        with open(os.path.join(s.dir, 'episodes.csv'), 'a', newline='', encoding='utf-8') as f:
            csv.writer(f).writerow([f'{r.t0:.3f}', f'{r.t0 + r.t:.3f}', r.name_replay if r.mode == 'replay' else (r.name or getattr(r, 'last', '')), r.mode, r.k + 1, m['piece'], m['src'], m['dst'], m['src_level'], m['dst_level'], r.why, result, note])
    def status(s):
        with s.lock:
            lim = s.safe.limits(); g = lambda v, i: None if not v else round(v[i], 2)
            return dict(unix=time.time(), backend=s.arm.name, state=s.safe.state, reason=s.safe.reason, slow=s.safe.slow, cam_after=s.cam_after, hover_probe=s.hover_probe, grip_offset=s.grip_corr, hover_top={str(k): list(v) for k, v in s.hover_top_by_k.items()}, owner=s.safe.owner, error=s.err, log_error=s.log_err, read_age=round(time.perf_counter() - s.t_read, 3), data_dir=s.dir, disk_gb=round(s.disk / 1e9, 1), start_pose=s.start_pose, z_lift_mm=s.dz_mm, pose=dict(s.pose), update=s.upd_cache, built=s.built, calib=dict(pan_zero_deg=s.pan_zero, pan_zero_target=s.pan_zero_saved, pan_zero_ramping=s.pan_zero_ramping, pan_zero_rate=PAN_ZERO_RATE, pan_zero_saved=s.pan_zero_saved, pending=abs(s.pan_zero_saved - s.pan_zero) > 1e-9, backup=s.calib_bak, mm_per_deg=round(MM_PER_DEG, 4), max_deg=PAN_ZERO_MAX, safe_height_mm=round(s.pose_z * 1000, 1), poses=[dict(name=k, deg=v) for k, v in s.poses.items()]), shift_mm=round(s.dr * 1000, 2), shift_t_mm=round(s.dt * 1000, 2), pick_lift_mm=round(s.dpz * 1000, 2), place=dict(on=bool(s.pl.get('place')), pause=s.place_pause(time.perf_counter()), **({} if not s.ca['last'] else dict(cam=dict(k=s.ca['last']['k'], result=s.ca['last']['cam'], why=s.ca['last']['why'], age=s.ca['last']['age'], ax=s.ca['last'].get('ax'))))),      # (T84)最後のカメラの判定(あれば)
                        model={**s.model.status(), 'blocked': s.model.check()}, detections=s.det, compare=s.cmp, link={**getattr(s.arm, 'link', {}), 'homing': s.homing.status()},
                        joints=[dict(name=j, model=g(s.model.action, i), target=g(s.safe.target, i), cmd=g(s.safe.cmd, i), present=g(s.present, i), min=lim[i][0], max=lim[i][1], **{k: g(s.tel.get(k), i) for k in TEL}) for i, j in enumerate(JOINTS)])
    def cam_ov(s):
        """(T91)画面の cam2 の重ね描き用。置く間の測り(cam_check の別の糸が出した最新の結果。画素の値 ov つき)と、手 k の基準・待つ間の補正の値を写すだけ。
        HTTP の糸で呼ぶ(周期は通らない。画像に触らない)。置く間でない・別の手の結果は res を出さない(place = false = 測っていない)"""
        w = s.cc.watch_last()
        with s.lock:
            m = s.model; run = m.phase == 'running' and m.mode in ('one', 'seven', 'seven_auto') and m.k < len(m.moves); key = (m.t0, m.k) if run else None
            place = run and bool(s.pl.get('place')) and s.pl.get('key') == key; k = m.k + 1 if run else None; h = s.hv
            hv = {x: h[x] for x in ('phase', 'e', 'delta', 'dt', 'after', 'dep', 'dr', 'dep_after', 'skip', 'top', 'tdr', 'top_after')} if key is not None and h['key'] == key and h['phase'] != 'idle' else None
            go = dict(phase=s.go['phase'], d_mm=s.go['D'], why=s.go['why'], line_mm=s.grip_line, plan_mm=-s._go_plan(), applied_mm=(-h['gdr'] if h['key'] == key and h['gdr'] else None)) if key is not None and s.grip_corr and k in s.grip_k and s.go['key'] == key else None      # (T100)試し B
            pb = dict(phase=s.pb['phase'], i=s.pb['i'], n=len(s.probe_dr), dr_mm=s.probe_dr[min(s.pb['i'], len(s.probe_dr) - 1)]) if key is not None and s.hover_probe and s.pb['key'] == key and s.pb['phase'] in PB_BUSY + ('done',) else None      # (T100)試し A
        la = s.ca['last']; af = dict(k=la['k'], result=la['cam'], why=la['why'], ax=la.get('ax'), line_deg=la.get('tilt'), age=round(time.time() - la['t'], 1)) if la and time.time() - la['t'] < 30 else None      # (T103)最後の放した後の判定(30 秒間)。ax = 塊の主軸の角
        o = dict(unix=time.time(), watch=bool(s.cam_watch), place=place, k=k, after=af, grip=go, probe=pb, top_goal_mm=(s.hover_top_by_k[k][0] if k in s.hover_top_by_k and s._top_on(k) else None), base_mm=s.cam_e_base.get(k) if k else None, line_mm=s._hv_line(k)[0] if k else s.hover_cam_line, dep_base_mm=s.hover_cam_dep_by_k.get(k, (None, None))[0] if k else None, dep_line_mm=s.hover_cam_dep_by_k.get(k, (None, None))[1] if k else None, hover=hv, res=None)
        if not s.cam_watch: o['why'] = '置く間の測り(cam_watch_log)が切ってある'
        elif not place: o['why'] = '置く間ではない(測っていない)'
        elif w is None or w.get('key') != key: o['why'] = 'この手の測りの結果がまだ無い'
        else: o['res'] = {x: w.get(x) for x in ('ok', 'why', 'g', 'lat', 'dep', 'theta', 't_img', 't_done', 'ov', 'top')}      # (T108)top = 上の口のずれ
        return o
    def post(s, path, d):
        if path == '/v1/calib/pan_zero': s.pan_zero_save(d); return {}
        if 'code' in s.upd_restart and (path in ('/v1/pose', '/v1/model/prepare', '/v1/model/start') or (path == '/v1/torque' and d.get('on') is True)): raise ValueError('更新したプログラムを入れた。制御サーバーと画面を起動し直してから(古いプログラムと新しいファイルが混ざらないように)')      # T25b R2
        with s.lock:
            now = time.perf_counter(); src = str(d.get('source', ''))[:20]
            if src == 'pose' and path in ('/v1/target', '/v1/jog', '/v1/release'): raise ValueError('その名前は、サーバーの中で使う')      # 外から名乗って、移動の持ち主になれないように(N1。'model' は、既存のテストが post で使うので断らない。方策本体は post を通らず safe.command を直接呼ぶ)
            def flag(k='on'):
                if not isinstance(d.get(k), bool): raise ValueError(f'{k} は true か false')
                return d[k]
            if path == '/v1/stop': s._pose_end('stopped', '停止ボタン'); s.safe.backoff = None; s.safe.stop(str(d.get('reason', '停止ボタン'))[:80], s.present if now - s.t_read <= s.safe.cfg.read_stale else None); s.safe.hand = None; s.model.cancel('停止ボタン')
            elif path == '/v1/hand/open': s._pose_end('stopped', 'ハンドを開く'); s.safe.open_hand(s.present if now - s.t_read <= s.safe.cfg.read_stale else None); s.model.cancel('ハンドを開く')
            elif path == '/v1/torque':
                if flag():
                    if s.homing.phase != 'idle': raise ValueError('原点合わせの途中')
                    if s.present is None or now - s.t_read > s.safe.cfg.read_stale: raise ValueError(getattr(s.arm, 'cal_msg', '') or '角度が読めない')
                    q = s.safe.arm_on(s.present)      # 先に今の角度を目標に書き、そのあとトルク
                    try:
                        if hasattr(s.arm, 'bus'): s.arm.set_torque(True, s.up(q))
                        else: s.arm.write(s.up(q)); s.arm.set_torque(True)
                    except Exception as e: s.safe.arm_off(); raise ValueError(f'トルクを入れられない: {e}')
                else:
                    try: s.arm.set_torque(False)
                    except Exception as e: s.safe.stop('脱力できない', None); raise ValueError(str(e))
                    s.safe.arm_off(); s.model.cancel('脱力'); s._pose_end('stopped', '脱力')
            elif path == '/v1/arm/reconnect': s.reconnect()
            elif path == '/v1/arm/connect':
                try: s.connect(d)
                except OSError as e: raise ValueError(f'つなげない: {e}')
            elif path.startswith('/v1/homing/'):
                if not hasattr(s.arm, 'bus') or s.safe.state != 'OFF': raise ValueError('実機につなぎ、脱力しているときだけ')
                k = path[11:]
                try:
                    if k == 'start':
                        if s.model.phase not in ('idle', 'ready'): raise ValueError('モデルの手を終えてから')
                        s.homing.start(s.arm)
                    elif k in ('middle', 'finish', 'cancel'): getattr(s.homing, k)(s.arm)
                    elif k == 'zero': set_zero(s.arm, d.get('sign') or [], d.get('offset') or [])
                    else: raise KeyError(path)
                except OSError as e: raise ValueError(str(e))
                if k in ('finish', 'zero') and s.dir: s._open()      # 角度の意味が変わるので、記録を分ける
            elif path == '/v1/pose': s.pose_start(d)
            elif path == '/v1/update/apply': s.update_apply(d)
            elif path == '/v1/update/undo': s.update_undo(d)
            elif path == '/v1/update/discard': s.update_discard(d)
            elif path == '/v1/update/reapply': s.update_reapply(d)
            elif path == '/v1/target': s.safe.command(d.get('deg') or [], src, now)
            elif path == '/v1/jog':      # 1 関節だけ動かす。deg = 今の指令からの量(度)
                i = d.get('joint'); v = d.get('deg')
                if type(i) is not int or not 0 <= i < 6 or s.safe.cmd is None: raise ValueError('関節の指定が違うか、トルクが入っていない')
                q = list(s.safe.cmd); q[i] += float(Safety._vec([v] * 6)[0]); s.safe.command(q, src, now)
            elif path == '/v1/release': s.safe.release(src)
            elif path == '/v1/clear':
                if getattr(s.arm, 'lost', False): raise ValueError('いったん脱力して、トルクを入れ直す')
                s.safe.clear()
                s._pose_end('stopped', '停止を解いた')      # 解いても、移動の続きは動かさない(M1)
            elif path == '/v1/slow':
                if s.model.phase == 'running': raise ValueError('推論中は変えられない')
                s.safe.slow = flag()
            elif path == '/v1/cam_after_stop':      # (T95)カメラの確かめで「入っていない」ときに止めるか。オフ = 記録だけ('log')。設定が 'off'(見ない)のときは変えない
                if s.cam_after == 'off': raise ValueError('カメラの確かめが切ってある(cam_after_check = "off")')
                s.ca_over = s.cam_after = 'stop' if flag() else 'log'
            elif path == '/v1/hover_probe': s.probe_over = s.hover_probe = flag()      # (T100)試し A のオン・オフ(推論中も変えられる。始まった試しは最後まで行う)
            elif path == '/v1/grip_offset': s.grip_over = s.grip_corr = flag()
            elif path == '/v1/hover_top':      # (T109)上の口で寄せる手の 目標[mm]・上限[mm] を画面から(推論中も変えられる。次の待つ間から効く。サーバーを起動し直すと設定に戻る)
                k, g_, mx = d.get('k'), d.get('goal_mm'), d.get('max_mm')
                if isinstance(k, bool) or not isinstance(k, int) or not 1 <= k <= 7: raise ValueError('k は 1〜7 の整数')
                if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in (g_, mx)) or not -30 <= g_ <= 30 or not 0 <= mx <= RR_CAM_MAX: raise ValueError(f'goal_mm は ±30、max_mm は 0〜{RR_CAM_MAX:g}')
                if not hasattr(s, 'top_over') or s.top_over is None: s.top_over = {}
                s.top_over[k] = (float(g_), float(mx)); s.hover_top_by_k[k] = (float(g_), s.hover_top_by_k.get(k, (0.0, HV_TOP_GAIN, 0.0))[1], float(mx))      # (T100)試し B のオン・オフ(推論中も変えられる。寄せるかは置く間の待つ間に決める)
            elif path == '/v1/compare': s.compare(d)
            elif path == '/v1/model/prepare': s.model.prepare(d)
            elif path == '/v1/model/start': s.model.start(d.get('gui') is True)
            elif path == '/v1/model/abort': s.model.abort()
            elif path == '/v1/model/result': s.model.result(flag('ok'), str(d.get('note', ''))[:200])
            elif path == '/v1/detections':      # カメラの検出の差し込み口。今は受け取って見せるだけで、モデルには入れない
                v = d.get('items')
                if not isinstance(v, list) or len(v) > 20: raise ValueError('items の形が違う')
                s.det = v
            elif path == '/v1/mock' and s.arm.name == 'fake': s.arm.bus.p.hand = flag('hand')
            elif path == '/v1/mock' and s.arm.name == 'mock':
                for k in ('stuck', 'dead'):
                    if k in d: setattr(s.arm, k, flag(k))
            else: raise KeyError(path)
        return {}
    def stand(s, ref=False):
        """(2026-12-13)台座を合わせる。今の記録の cam2 の一番新しい画像で、基準(config/stand_ref.json)からのずれを返す。ref=True なら、その画像で基準を取り直す。
        計算は stand_check.py(numpy と Pillow)。腕には触らない。重い計算なので、腕の制御の鍵は持たない"""
        import glob, stand_check as SC
        with s.lock: d = s.dir
        with s.stand_lock: return s._stand(d, ref, glob, SC)
    def _stand(s, d, ref, glob, SC):
        f = sorted(glob.glob(os.path.join(d, 'cam2', '*.jpg')))[-3:] if d else []      # 映像の記録の中の新しい 3 枚
        lv = os.path.join(s.kit, 'data', 'stand_live_cam2.jpg')      # 画面の「台座の案内」の間、記録していなくても画面が 1 秒ごとに置く 1 枚
        if os.path.exists(lv): f.append(lv)
        f.sort(key=lambda x: os.path.getmtime(x) if os.path.exists(x) else 0)
        if not f: raise ValueError('cam2 の画像が無い(画面で cam2 を映しているか)')
        A = None
        for img in f[::-1]:      # 書いている途中の画像は読めないことがあるので、新しい順に試す
            try: A = SC.read(img); break
            except Exception: pass
        if A is None: raise ValueError('cam2 の画像が読めない')
        rf = os.path.join(s.kit, 'config', 'stand_ref.json'); name = os.path.basename(img)
        age = round(time.time() - os.path.getmtime(img), 1)
        if ref: R = SC.make_ref(A, img, rf); return dict(ref=True, made=R['made'], image=name)
        R, G = SC.load_ref(rf)
        if R is not None and R.get('size') and R['size'] != [int(A.shape[1]), int(A.shape[0])]: raise ValueError(f'cam2 の画像の大きさ {A.shape[1]}×{A.shape[0]} が基準のとき {R["size"][0]}×{R["size"][1]} と違う。cam2 の設定を戻すか、基準を取り直す')
        if R is None: return dict(ref=False, image=name, age_s=age, size=[int(A.shape[1]), int(A.shape[0])])
        return dict(ref=True, made=R['made'], image=name, age_s=age, **SC.analyze(A, R, G))
    def close(s):
        s.run = False; s.th.join(1); s.cc.close()
        if s.model.inf: s.model.inf.close()
        if hasattr(s.arm, 'close'): s.arm.close()
        if s.f: s.f.close()
def remote_cfg(kit):
    """(2026-12-13)ほかの PC から読み取りを受け付ける設定。config/local.toml の [remote]。無ければ None(今までと同じ、この PC からだけ)
    listen = "0.0.0.0"、allow = ["192.168.1.20"](受け付ける IP)、token = "16 文字以上の合言葉"(要求の X-So101-Token)"""
    lf = os.path.join(kit, 'config', 'local.toml')
    if not os.path.exists(lf): return None
    r = toml(lf).get('remote')
    if not r: return None
    listen, allow, token = str(r.get('listen', '127.0.0.1')), r.get('allow', []), str(r.get('token', ''))
    if not isinstance(allow, list) or not allow or not all(isinstance(x, str) for x in allow) or len(token) < 16: raise ValueError('local.toml の [remote] がおかしい(allow = ["IP", …]、token は 16 文字以上)')
    return dict(listen=listen, allow=set(allow), token=token)
REC = re.compile(r'^(\d{8}_\d{6}(_\d+)?|_data)$')      # 記録のフォルダの名前。_data は data の直下のファイル(stand_check_*.png など)
def rec_dir(kit, name):
    if not REC.match(name or ''): raise KeyError(name)
    d = os.path.join(kit, 'data') if name == '_data' else os.path.join(kit, 'data', name)
    if not os.path.isdir(d): raise KeyError(name)
    return d
def rec_files(kit, name):
    d = rec_dir(kit, name); out = []
    if name == '_data': return [[f, os.path.getsize(os.path.join(d, f)), round(os.path.getmtime(os.path.join(d, f)), 3)] for f in sorted(os.listdir(d)) if os.path.isfile(os.path.join(d, f))]
    for r, _, fs in os.walk(d):
        for f in fs: p = os.path.join(r, f); st = os.stat(p); out.append([os.path.relpath(p, d).replace(os.sep, '/'), st.st_size, round(st.st_mtime, 3)])
    return sorted(out)
def rec_list(kit):
    d = os.path.join(kit, 'data'); out = []
    for n in sorted(os.listdir(d)) if os.path.isdir(d) else []:
        if not REC.match(n) or not os.path.isdir(os.path.join(d, n)): continue
        fs = rec_files(kit, n); out.append(dict(name=n, files=len(fs), bytes=sum(f[1] for f in fs), mtime=max([f[2] for f in fs] or [0])))
    return out
def rec_path(kit, name, rel):
    d = os.path.realpath(rec_dir(kit, name)); p = os.path.realpath(os.path.join(d, rel or ''))
    if not rel or os.path.isabs(rel) or '..' in rel.replace('\\', '/').split('/') or not p.startswith(d + os.sep) or not os.path.isfile(p) or (name == '_data' and os.path.dirname(p) != d): raise KeyError(rel)
    return p
class Srv(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = os.name != 'nt'      # Windows では、2 つ目のサーバーが同じ番号で動いてしまうため
def make(ctl, port, remote=None, kit=None):
    """remote: remote_cfg() の値。あれば listen の番地で待ち、allow の IP から、合言葉つきの読み取り(GET)だけを受け付ける。腕を動かす要求(POST)は、この PC からだけ"""
    class H(BaseHTTPRequestHandler):
        timeout = 5
        def log_message(s, *a): pass
        def out(s, code, d):
            b = json.dumps(d, ensure_ascii=False).encode(); s.send_response(code); s.send_header('Content-Type', 'application/json; charset=utf-8'); s.send_header('Content-Length', str(len(b))); s.end_headers(); s.wfile.write(b)
        def local(s):      # ブラウザの知らないページから動かされないように(Origin つき・別の Host 名を断る)
            return not s.headers.get('Origin') and (s.headers.get('Host') or '').split(':')[0] in ('127.0.0.1', 'localhost') and s.client_address[0] in ('127.0.0.1', '::1')      # 相手の番地も見る(ほかの PC から受け付けるとき、Host を偽られても通さない)
        def far(s):        # ほかの PC からの読み取り: 許した IP、合言葉が合う、Origin なし(ブラウザのページからは断る)
            return bool(remote) and not s.headers.get('Origin') and s.client_address[0] in remote['allow'] and hmac.compare_digest((s.headers.get('X-So101-Token') or '').encode(), remote['token'].encode())
        def records(s):    # 記録の一覧・ファイルの一覧・ファイルの中身(読むだけ)
            u = urllib.parse.urlsplit(s.path); parts = u.path.split('/'); k = s.server.kit or s.server.ctl.kit
            try:
                if u.path == '/v1/records': return s.out(200, dict(records=rec_list(k)))
                if len(parts) == 5 and parts[4] == 'files': return s.out(200, dict(files=rec_files(k, parts[3])))
                if len(parts) == 5 and parts[4] == 'file':
                    p = rec_path(k, parts[3], urllib.parse.parse_qs(u.query).get('path', [''])[0]); n = os.path.getsize(p)
                    s.send_response(200); s.send_header('Content-Type', 'application/octet-stream'); s.send_header('Content-Length', str(n)); s.end_headers()
                    with open(p, 'rb') as f: shutil.copyfileobj(f, s.wfile, 1 << 20)
                    return
            except KeyError: pass
            s.out(404, dict(error='無い'))
        def do_GET(s):
            loc = s.local()
            if not loc and not s.far(): return s.out(403, dict(error='拒否'))
            if s.path.startswith('/v1/records'): return s.records()
            if s.path == '/v1/stand':      # 台座を合わせる(読むだけ。ほかの PC からも見られる)
                try: return s.out(200, s.server.ctl.stand())
                except ValueError as e: return s.out(409, dict(error=str(e)))
            if s.path == '/v1/cam_ov': return s.out(200, s.server.ctl.cam_ov())      # (T91)cam2 の重ね描き(読むだけ。ほかの PC からも見られる)
            if not loc and s.path.split('?')[0] != '/v1/status': return s.out(403, dict(error='ほかの PC からは、状態と記録の読み取りだけ'))
            if s.path in ('/v1/status', '/v1/status?ui=1'):
                if s.path.endswith('ui=1') and loc: s.server.ctl.t_gui = time.perf_counter()      # 画面が動いている印(この PC の画面だけ)
                s.out(200, s.server.ctl.status())
            elif s.path == '/v1/models': s.out(200, dict(models=s.server.ctl.model.models()))
            elif s.path == '/v1/ports':
                try: s.out(200, dict(ports=ports()))
                except Exception as e: s.out(200, dict(ports=[], error=repr(e)))
            else: s.out(404, dict(error='無い'))
        def upload(s):
            """(T25)POST /v1/update/upload。ほかの PC からの、ただ 1 つの書き込み。[remote] の allow の IP(この PC 自身も可)で、Origin なし、署名つき。本体は zip(20 MB まで)"""
            ip = s.client_address[0]
            try:
                if s.headers.get('Origin') or not (s.local() or (bool(remote) and ip in remote['allow'])): return s.out(403, dict(error='拒否'))
                n = int(s.headers.get('Content-Length') or 0)
                if not 0 < n <= UP.MAX_BYTES: return s.out(413, dict(error='大きさがおかしい(0 より大きく 20 MB まで)'))
                body = s.rfile.read(n); uid = s.server.ctl.update_upload({k: s.headers.get(k) for k in ('X-So101-Ts', 'X-So101-Nonce', 'X-So101-Sig')}, body, ip); s.out(200, dict(ok=True, id=uid))
            except UP.UpdateError as e: s.out(e.code, dict(error=str(e)))
            except Exception as e: s.out(500, dict(error='受け取りに失敗した'))      # 腕は止めない(状態は変わっていない)
        def do_POST(s):
            if s.path == '/v1/update/upload': return s.upload()
            if not s.local() or not (s.headers.get('Content-Type') or '').startswith('application/json'): return s.out(403, dict(error='拒否'))
            try:
                n = int(s.headers.get('Content-Length') or 0)
                if not 0 <= n <= 8192: return s.out(413, dict(error='大きすぎる'))
                d = json.loads(s.rfile.read(n) or b'{}')
                if not isinstance(d, dict): raise ValueError('JSON の形が違う')
                if s.path == '/v1/stand/ref': return s.out(200, s.server.ctl.stand(ref=True))
                s.server.ctl.post(s.path, d); s.out(200, dict(ok=True))
            except KeyError: s.out(404, dict(error='無い'))
            except (ValueError, TypeError) as e: s.out(409, dict(error=str(e)))
            except Exception as e: s.server.ctl.post('/v1/stop', {'reason': '制御の例外'}); s.out(500, dict(error=repr(e)))
    h = Srv((remote['listen'] if remote else '127.0.0.1', port), H); h.ctl = ctl; h.kit = kit; return h
if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--port', type=int, default=8901); ap.add_argument('--kit', default=os.path.dirname(HERE)); a = ap.parse_args()
    for st in (sys.stdout, sys.stderr): st.reconfigure(encoding='utf-8', errors='replace')
    def fail(msg):      # 起動できないとき、窓が消えずに理由が読めるように止まる(start.bat では窓が最小化されている)
        print(f'制御サーバーを起動できません: {msg}', flush=True)
        try: input('Enter で閉じます')
        except EOFError: pass
        sys.exit(1)
    try: rc = remote_cfg(os.path.abspath(a.kit))
    except ValueError as e: fail(e)
    try: h = make(None, a.port, rc, os.path.abspath(a.kit))      # 先に番号を取る(二重に起動したとき、腕にも記録にも触らないため)
    except OSError as e: fail(f'この番号 {a.port} は使われています。制御サーバーがすでに動いていませんか: {e}')
    try: UP.finish_staged(os.path.abspath(a.kit))      # 前の更新で、使われていて置き換えられなかったファイルを置き換える(画面が動いていれば、そのまま)
    except Exception: pass
    try: c = h.ctl = Controller(MockArm(), os.path.abspath(a.kit))
    except (ValueError, KeyError, OSError) as e: h.server_close(); fail(e)
    print(f'腕の制御サーバー(模擬の腕)が動いています。記録: {c.dir}\n閉じると腕の制御が終わります。', flush=True)
    if rc: print(f'ほかの PC からの読み取りを受け付けます: {rc["listen"]}:{a.port}、許す IP {sorted(rc["allow"])}(腕を動かす操作は、この PC からだけ)', flush=True)
    try: h.serve_forever()
    except KeyboardInterrupt: pass
    finally: h.server_close(); c.close()
