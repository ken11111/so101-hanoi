"""実機の腕へ出す指令の安全フィルタと状態の管理(2026-12-10)。標準ライブラリだけ。角度は度、時刻は秒(外から渡す)。腕には触らない
状態: OFF(脱力) → HOLD(トルクあり・止まる) ⇄ MOVING(指令に従う)、異常や停止ボタンで STOPPED(その場で保持。clear するまで動かない)"""
import math
JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
LIM_URDF = [(-110.0, 110.0), (-100.0, 100.0), (-96.8, 96.8), (-95.0, 95.0), (-157.2, 157.2), (-10.0, 100.0)]   # so_arm101/config/joint_limits.yaml と同じ
class Config:
    margin = 1.0            # 動ける範囲の端から離す量[度]。g3g の肩の指令 −99.5° は −99° に切られる
    rate = [90.0] * 5 + [200.0]   # 指令の速さの上限[度/秒]。g3g の実績で、90 を越える指令は腕で 0.1〜1.2 %、ハンド 200 は 99 % 点の少し上
    first_rate = 20.0       # はじめて動かすときなど、slow=True のときの上限
    watchdog = 0.3          # この秒数、指令が来なければ止まる(20 Hz で 6 回ぶん)
    follow_err = 20.0       # 指令と実際の差がこれを越えたまま follow_sec 続いたら異常(何かに当たった、下がった)。実機で測って決め直す
    follow_sec = 0.5
    grip_sec, grip_move = 0.2, 2.0   # この秒数のハンドの動きが、この角度[度]以下なら「止まっている」。シミュレーションの 98 手で、運ぶ間に越えたのは 0.03 %、閉じる途中はほとんど越える
    open_step, open_rate = 30.0, 60.0   # 「ハンドを開く」の 1 回の量[度]と速さ[度/秒]
    read_stale = 0.3        # 角度の読み取りがこれより古ければ異常
    place_load_pct = 0.0    # (2026-12-13 段階 2、B-2)>0: 置く間に、肩の負荷がこの値より下へ押す向き(−)に越えたら当たり。0 は使わない。案 20
    place_follow_deg = 0.0  # >0: 置く間に、肩の「指令 − 実際」が −この値 より下なら当たり。0 は使わない。案 1.0
    place_backoff_mm = 20.0 # 当たったら、手をこの量だけ真上へ上げてから止まる
class Assist:
    """重さと摩擦で届かない分を、腕の 5 関節の指令に少しずつ足す(2026-12-11)。サーボは位置のずれに比例した力しか出さず、実機では持ち上げて止まると肩・ひじが 2〜4° 届かない。
    比べる相手は、いつもの遅れ(LAG 秒)でならした指令。動いている間の遅れを「届かない」と取り違えないため。
    足すのは HOLD・MOVING の間だけ。止まったら 0 に戻す(何かに当たって止まったとき、押し続けないため)"""
    LAG, KI, DEAD, RATE = 0.10, 2.0, 0.4, 5.0      # 遅れ[秒](実機の 5 関節で 0.08〜0.13)、足す速さ[1/秒]、この差[度]までは足さない、足す速さの上限[度/秒]
    def __init__(s, limit=5.0): s.limit = limit; s.reset()
    def reset(s): s.bias, s.ref, s.t = [0.0] * 5, None, None
    def apply(s, state, cmd, present, t_read, now):
        """腕へ書く角度を返す。cmd は変えない"""
        if state not in ('HOLD', 'MOVING') or s.limit <= 0: s.reset(); return list(cmd)
        if s.ref is None: s.ref, s.t = list(cmd[:5]), now
        dt = min(max(now - s.t, 0.0), 0.1); s.t = now
        s.ref = [r + (c - r) * (1 - math.exp(-dt / s.LAG)) for r, c in zip(s.ref, cmd)]
        if present is not None and now - t_read < 0.06:      # 角度が読めていないときは、足す量を変えない
            for i in range(5):
                e = s.ref[i] - present[i]; e = math.copysign(max(abs(e) - s.DEAD, 0.0), e)
                s.bias[i] = min(max(s.bias[i] + min(max(s.KI * e, -s.RATE), s.RATE) * dt, -s.limit), s.limit)
        return [c + b for c, b in zip(cmd, s.bias)] + [cmd[5]]
class Safety:
    def __init__(s, cfg=None):
        s.cfg = cfg or Config(); s.state, s.reason = 'OFF', ''; s.slow = True; s.target = s.cmd = None; s.owner = None
        s.t_cmd = s.t_step = s.t_bad = None; s.hand = None; s.grip = []     # hand: 「ハンドを開く」の行き先、grip: 最近のハンドの (時刻, 角度)
        s.backoff = None; s.place_rate = None      # backoff: 当たったあと、止まったまま上げる行き先(B-2)。place_rate: 置く間の腕の速さの上限(B-1、サーバーが周期ごとに入れる)
    def limits(s): return [(a + s.cfg.margin, b - s.cfg.margin) for a, b in LIM_URDF]
    def arm_on(s, present):
        """トルクを入れる前に呼ぶ。返す角度を先に Goal へ書いてから、トルクを入れること(前回の Goal が残っていると動き出す)"""
        if s.state != 'OFF': raise ValueError(f'{s.state} ではトルクを入れられない')
        p = s._vec(present); s.state, s.reason = 'HOLD', ''; s.cmd = list(p); s.target = None; s.owner = None; s.t_step = s.t_bad = None; s.hand = None; s.grip = []; s.backoff = None
        return list(p)
    def arm_off(s): s.state, s.reason, s.cmd, s.target, s.owner = 'OFF', '', None, None, None; s.hand = None; s.grip = []; s.backoff = None
    def command(s, deg, source, now):
        """指令を受ける。拒むときは例外。範囲の外は端に切る"""
        if s.state not in ('HOLD', 'MOVING'): raise ValueError(f'{s.state} では動かせない({s.reason})')
        if s.owner not in (None, source): raise ValueError(f'{s.owner} が操作中')
        v = s._vec(deg); s.target = [min(max(x, a), b) for x, (a, b) in zip(v, s.limits())]
        s.owner, s.t_cmd, s.state = source, now, 'MOVING'
        return [abs(x - y) > 1e-9 for x, y in zip(v, s.target)]          # 切った関節
    def stop(s, reason, present):
        """その場で止める。指令を今の角度に 1 回だけ合わせる(毎回合わせると、重さで少しずつ下がる)。
        何かを握って止まっているハンドだけは、指令を残す(合わせると握る力が抜け、コマが落ちる)"""
        if s.state == 'OFF': return
        if s.state != 'STOPPED' and present is not None:
            p = s._vec(present); s.cmd = p[:5] + [s.cmd[5] if s.gripping(p[5]) else p[5]]
        s.state = 'STOPPED'; s.reason = s.reason or reason; s.target = None; s.owner = None
    def back_off(s, goal, reason, present):
        """(B-2)当たったとき。その場で止め(STOPPED)、そのあと腕の 5 関節だけ goal へゆっくり(first_rate)動かして止まる。ハンドは stop と同じ扱い。
        すでに止まっていたら何もしない。停止ボタン・「ハンドを開く」・clear で、上げるのをやめる"""
        if s.state not in ('HOLD', 'MOVING') or present is None: s.stop(reason, present); return
        s.stop(reason, present); s.backoff = s._vec(list(goal[:5]) + [s.cmd[5]])
    def gripping(s, g):
        """握って止まっているか: 指令が今より閉じる側で、ハンドが最近動いていない。閉じている途中なら False(止めたら、そこで止まる)"""
        v = [x for _, x in s.grip]
        return s.cmd[5] < g and len(v) > 1 and s.grip[-1][0] - s.grip[0][0] >= s.cfg.grip_sec and max(v + [g]) - min(v + [g]) <= s.cfg.grip_move
    def open_hand(s, present):
        """指を挟んだときなど。腕を止め、ハンドだけ少し開く。停止中でも効く"""
        if s.state == 'OFF': raise ValueError('脱力しているので、手で開けます')
        g = s.cmd[5] if present is None else max(s.cmd[5], s._vec(present)[5])      # 握る指令は実際より閉じる側なので、実際の角度から開く
        s.backoff = None; s.stop('ハンドを開く', present); s.cmd[5] = g; s.hand = min(g + s.cfg.open_step, s.limits()[5][1])
    def clear(s):
        if s.state != 'STOPPED': raise ValueError('止まっていない')
        s.state, s.reason, s.t_bad, s.t_step, s.hand = 'HOLD', '', None, None, None; s.backoff = None
    def step(s, present, t_read, now):
        """周期ごとに呼ぶ。腕へ出す指令を返す(OFF なら None)"""
        dt = 0.0 if s.t_step is None else min(max(now - s.t_step, 0.0), 0.1); s.t_step = now        # 周期が空いても一度に大きく動かさない
        if s.state == 'OFF': return None
        if present is not None and (not s.grip or t_read > s.grip[-1][0]):
            s.grip.append((t_read, float(present[5])))
            while len(s.grip) > 2 and t_read - s.grip[1][0] >= s.cfg.grip_sec: s.grip.pop(0)      # 間隔が空いても、grip_sec より前の値を 1 つ残す
        if s.hand is not None:
            s.cmd[5] = max(s.cmd[5], min(s.cmd[5] + s.cfg.open_rate * dt, s.hand))
            if s.cmd[5] >= s.hand: s.hand = None
        if s.state == 'STOPPED' and s.backoff is not None:      # 当たったあと上げる(B-2)。読めない・離れすぎたら、その場でやめる
            if present is None or now - t_read > s.cfg.read_stale or max(abs(a - b) for a, b in zip(s.cmd[:5], s._vec(present)[:5])) > s.cfg.follow_err: s.backoff = None
            else:
                s.cmd[:5] = [c + min(max(g - c, -s.cfg.first_rate * dt), s.cfg.first_rate * dt) for c, g in zip(s.cmd[:5], s.backoff[:5])]
                if max(abs(c - g) for c, g in zip(s.cmd[:5], s.backoff[:5])) < 1e-6: s.backoff = None
        if s.state in ('HOLD', 'MOVING'):
            if present is None or now - t_read > s.cfg.read_stale: s.stop('角度が読めない', None); return s.cmd
            p = s._vec(present); bad = max(abs(a - b) for a, b in zip(s.cmd[:5], p[:5])) > s.cfg.follow_err   # ハンドはコマを握ると届かないので見ない
            s.t_bad = (s.t_bad if s.t_bad is not None else now) if bad else None
            if bad and now - s.t_bad >= s.cfg.follow_sec: s.stop('指令と実際の角度が離れすぎた', p); return s.cmd
        if s.state == 'MOVING':
            if now - s.t_cmd > s.cfg.watchdog: s.stop('指令が途切れた', p); return s.cmd
            r = [min(x, s.cfg.first_rate) for x in s.cfg.rate] if s.slow else list(s.cfg.rate)
            if s.place_rate: r = [min(x, s.place_rate) for x in r[:5]] + r[5:]      # 置く間は腕だけ遅く(B-1)。ハンドは変えない
            s.cmd = [c + min(max(g - c, -v * dt), v * dt) for c, g, v in zip(s.cmd, s.target, r)]
        return s.cmd
    def release(s, source):
        """操作を終えて、止まって待つ"""
        if s.state == 'MOVING' and s.owner == source: s.state, s.target, s.owner = 'HOLD', None, None
    @staticmethod
    def _vec(v):
        v = list(v)
        if len(v) != 6 or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in v): raise ValueError('6 個の有限な数ではない')
        return [float(x) for x in v]
