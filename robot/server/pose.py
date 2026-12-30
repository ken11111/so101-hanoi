"""姿勢へ移動の経路づくり(2026-12-14 T24、T24b で直した)。標準ライブラリと lift・infer だけ。腕にも時計にも触らない(時刻は呼ぶ側が渡す)。
経路は 3 段: ① 上げる(今の土台の向きのまま、手を真上へ)→ ② 回す(土台・手首の回りを目標へ。腕の曲げは、目標を同じ高さまで上げた形へ。握りは今のまま)→ ③ 下ろす(目標の真上から真下へ。握りは目標へ)。
①③は、周期ごとに lift.up(q, dz·f, w=1) で角度を作る(手首の軸を真上・真下に動かし、手の向きを変えない。T24b: 関節の直線補間だと、途中で外へ 13〜15 mm ふくらんだ)。
時間は、一番動く関節が rate[度/秒] 以下になるよう、経路を細かく見て決める。角度は「見かけの角度」(モデルと同じ世界。実機へ出す前の up() の手前)。
指令は safety の command を通して出すので、停止ボタン・当たり・読み取りの古さ・指令の途切れは、そのまま効く"""
import math
import numpy as np
import lift, infer
Z_SAFE = 0.25      # 手首の軸(lift.hand_z の「手先」)の安全な高さ[m]。T24b: 200 → 250 mm。ハンドの先とコマの底は、これよりずっと下にある(下の余裕の検査)
RATE = 20.0        # 関節ごとの速さの上限[度/秒]。制御サーバーの「ゆっくり」(slow_rate 20)と同じ
STAGES = ('上げる', '回す', '下ろす')
ROD_TIP, PILE_TOP, MARGIN = 0.140, 0.153, 0.030      # 棒の先、3 段の山の上(15 + 3×46 mm)、必要な余裕[m]。detector/geom.py の台座 15 mm・棒 125 mm・コマ 46 mm
GRIP_TIP = np.array([-0.0079, -0.000218, -0.0981274])      # URDF の gripper_frame(ハンドの先の目安)。手首の回りの座標
PIECE_L = np.array(infer.EST_REL['ring_l']); PIECE_HALF = 0.023      # 持った大のコマの中心(手から見て)と、中心から底までの距離
def clear_heights(q):
    """(ハンドの先の高さ, 持った大のコマの底の高さ)[m]。手首の軸の位置は infer.fk(土台の回りで回るので水平の位置も出る)"""
    T = infer.fk(np.radians(np.asarray(q[:5], float))); return float((T[:3, :3] @ GRIP_TIP + T[:3, 3])[2]), float((T[:3, :3] @ PIECE_L + T[:3, 3])[2]) - PIECE_HALF
def tip_xy(q):
    T = infer.fk(np.radians(np.asarray(q[:5], float))); c = T[:3, :3] @ GRIP_TIP + T[:3, 3]; return float(c[0]), float(c[1])
def raised(q, z_safe=Z_SAFE):
    """手首の軸が z_safe より低ければ、土台・手首の回り・ハンドは変えず、肩・ひじ・手首の曲げで真上へ上げた角度。届かなければ ValueError"""
    z = lift.hand_z(q)
    return list(q) if z >= z_safe else lift.up(list(q), z_safe - z, w=1.0)
def _dur(fn, rate, n=100):
    """fn(f)(f = 0〜1)の経路を、f を一定の速さで進めたとき、どの関節も rate 以下になる時間[秒](細かく見て、2 % の余裕)"""
    prev = fn(0.0); m = 0.0
    for k in range(1, n + 1):
        cur = fn(k / n); m = max(m, max(abs(x - y) for x, y in zip(cur, prev)) * n); prev = cur
    return m * 1.02 / rate
def plan(q0, q1, z_safe=Z_SAFE, lim=None, rate=RATE):
    """今の角度 q0 から目標 q1 への経路 [(段の名前, f → 角度, 時間[秒])](動かない段は入れない)。
    範囲の外(lim)・高さを上げられない・回す段の余裕(ハンドの先が棒の先 + 30 mm、持った大のコマの底が 3 段の山 + 30 mm)が足りないときは ValueError"""
    q0, q1 = [float(x) for x in q0], [float(x) for x in q1]
    d0 = max(z_safe - lift.hand_z(q0), 0.0); d1 = max(z_safe - lift.hand_z(q1), 0.0)
    def s1(f): return list(q0) if f <= 0 or not d0 else lift.up(list(q0), d0 * f, w=1.0)
    a = s1(1.0); b = lift.up(list(q1), d1, w=1.0) if d1 else list(q1); b[5] = q0[5]
    def s2(f): return [x + (y - x) * f for x, y in zip(a, b)]
    def s3(f):
        if f >= 1: return list(q1)
        q = lift.up(list(q1), d1 * (1 - f), w=1.0) if d1 else list(q1); q[5] = q0[5] + (q1[5] - q0[5]) * f; return q
    segs = []
    for name, fn in zip(STAGES, (s1, s2, s3)):
        if max(abs(x - y) for x, y in zip(fn(0.0), fn(1.0))) > 1e-6: segs.append((name, fn, _dur(fn, rate)))
    for name, fn, _ in segs:
        for k in range(0, 101):
            q = fn(k / 100)
            if lim is not None and any(not lo - 1e-9 <= x <= hi + 1e-9 for x, (lo, hi) in zip(q, lim)): raise ValueError('途中の姿勢が動ける範囲の外')
            if name == '回す':
                tip, bot = clear_heights(q)
                if tip < ROD_TIP + MARGIN - 1e-9 or bot < PILE_TOP + MARGIN - 1e-9: raise ValueError(f'回す途中が低い(ハンドの先 {tip*1000:.0f} mm・コマの底 {bot*1000:.0f} mm。棒の先 + 30 mm = {(ROD_TIP+MARGIN)*1000:.0f}、山 + 30 mm = {(PILE_TOP+MARGIN)*1000:.0f})。safe_height_mm を上げる')
    return segs
class Move:
    """経路を時間で進める。at(t) は、始めから t 秒の目標の角度。segs = [(段の名前, 始め, 終わり, 時間)]"""
    def __init__(s, q0, q1, rate=RATE, z_safe=Z_SAFE, lim=None):
        s.parts = plan(q0, q1, z_safe, lim, rate); s.segs = [(n, fn(0.0), fn(1.0), d) for n, fn, d in s.parts]; s.total = sum(x[2] for x in s.parts); s.q1 = [float(x) for x in q1]
    def at(s, t):
        """(段の名前, 目標の角度, 段の番号, 終わったか)"""
        for i, (n, fn, d) in enumerate(s.parts):
            if t < d: return n, fn(t / d), i, False
            t -= d
        return (s.parts[-1][0] if s.parts else ''), list(s.q1), max(len(s.parts) - 1, 0), True
