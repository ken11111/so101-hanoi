"""手先の高さを足す(場所ごとの直し)。角度 → 手首の軸の位置 → 高さ +dz → 角度。手は真上へ平行に動き、横の位置と向きは変わらない。
腕の土台の下に dz の板を敷いたのと同じ。土台の回転・手首の回転・ハンドは変えない。始めの姿勢の近く(手先が土台に近い)では足す量を 0 へ減らす。
肩・ひじ・手首の曲げの軸は平行なので、腕の面の中の 2 本のリンクとして式で解く(制御の周期ごとに使うので、繰り返しの計算と numpy を使わない)"""
import math
import numpy as np
from infer import CHAIN, ARM, PAN_X
Z_CLEAR = 0.182         # 手先(見かけ)がこれより上なら、持ったコマの底が棒の先(0.140)より上(コマの底は手先の約 0.034 下)。横にずらす量は、この上でだけ変える
R0, R1 = 0.12, 0.17      # 手先(gripper_frame)の水平の距離[m]: R0 以下で 0、R1 以上で全部足す。始めの姿勢 0.10、棒をつかむ・放す姿勢 0.20〜0.23
def _frames(q):          # 起動時だけ使う。各関節の位置(numpy)
    T = np.eye(4); qd = dict(zip(ARM, np.radians(q))); P = {}
    for n, xyz, R, ax in CHAIN:
        A = np.eye(4); A[:3, :3] = R; A[:3, 3] = xyz; T = T @ A
        if ax is not None:
            a = ax / np.linalg.norm(ax); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]]); t = qd[n]
            B = np.eye(4); B[:3, :3] = np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K; T = T @ B
        P[n] = T.copy()
    from infer import fk
    P['tip'] = fk(np.radians(q)); return P
def _uv(p): return (p[0] - PAN_X, p[2])                     # 土台が 0° のときの、腕の面の座標(土台の軸からの水平, 高さ)
def _ang(a, b): return math.atan2(b[1] - a[1], b[0] - a[0])
def _geo(q):
    P = _frames(q); S, E, W, G = (_uv(P[k][:3, 3]) for k in ('shoulder_lift', 'elbow_flex', 'wrist_flex', 'tip'))
    return S, E, W, G, _ang(S, E), _ang(E, W), _ang(W, G)
_Z = [0.0] * 5; S, E0, W0, G0, A1, A2, A3 = _geo(_Z)
L1, L2, L3 = math.dist(S, E0), math.dist(E0, W0), math.dist(W0, G0)
def _sg(k, i):           # 関節 k を 1° 動かしたとき、リンク i の向きが変わる量(+1 か −1)
    q = list(_Z); q[k] = 1.0; g = _geo(q); return round((g[4 + i] - (A1, A2, A3)[i]) / math.radians(1))
SG = [_sg(1, 0), _sg(2, 1) - _sg(2, 0), _sg(3, 2) - _sg(3, 1)]      # 肩・ひじ・手首の曲げの向き
assert all(abs(x) == 1 for x in SG) and _sg(1, 1) == _sg(1, 0) == _sg(1, 2) and _sg(2, 2) == _sg(2, 1), 'リンクの向きの関係が想定と違う'
def _pose(q):            # q[1:4](度)→ 手首の軸の位置、手先の位置
    a, b, c = (math.radians(x) * s for x, s in zip(q[1:4], SG))
    p1 = A1 + a; p2 = A2 + a + b; p3 = A3 + a + b + c
    W = (S[0] + L1 * math.cos(p1) + L2 * math.cos(p2), S[1] + L1 * math.sin(p1) + L2 * math.sin(p2))
    return W, (W[0] + L3 * math.cos(p3), W[1] + L3 * math.sin(p3)), p1, p2
def weight(r): return min(1.0, max(0.0, (r - R0) / (R1 - R0)))
def _wrap(x): return (x + math.pi) % (2 * math.pi) - math.pi
def hand_z(q): return _pose(q)[1][1]      # 手先の高さ[m](見かけ)
def up(q6, dz, dr=0.0, w=None):
    """見かけの角度(シミュレーションと同じ世界)→ 腕へ送る角度。dz: 高さに足す[m]、dr: 土台から遠い向きに足す[m]。
    w: 足す割合を決め打ちする(0〜1)。None なら手先の距離から weight()。姿勢への移動(pose.py)が、始めの姿勢の近くでも手を上げるために w=1 で使う"""
    if (not dz and not dr) or q6 is None: return q6
    W, G, p1, p2 = _pose(q6); w = weight(abs(G[0])) if w is None else w
    if w == 0: return list(q6)
    x, y = W[0] + math.copysign(1.0, G[0]) * dr * w - S[0], W[1] + dz * w - S[1]; d2 = x * x + y * y      # 符号は dr のまま(T38: 前は copysign(dr * w, G[0]) で dr の符号を捨て、負の dr(内へ)が外への動きになっていた)
    c = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if not -1 < c < 1: raise ValueError('高さを足すと、腕が届かない')
    th0 = _wrap(p2 - p1); th = math.copysign(math.acos(c), th0)          # 今と同じ側の曲がり方
    n1 = math.atan2(y, x) - math.atan2(L2 * math.sin(th), L1 + L2 * math.cos(th))
    da = _wrap(n1 - p1); db = _wrap(th - th0)
    q = list(q6); q[1] += math.degrees(da) * SG[0]; q[2] += math.degrees(db) * SG[1]; q[3] -= math.degrees(da + db) * SG[2]   # 手の向きは変えない
    return q
def down(q6, dz, dr=0.0):
    """腕で読んだ角度 → 見かけの角度(up の逆)"""
    if (not dz and not dr) or q6 is None: return q6
    q = list(q6)
    for _ in range(12):      # 6 → 12(T38: 内へ大きく寄せる負の dr で、収束が少し遅い。誤差 1e-6 に入れば、すぐ抜ける)
        u = up(q, dz, dr); e = [b - c for b, c in zip(u, q6)]; q = [a - x for a, x in zip(q, e)]
        if max(abs(x) for x in e) < 1e-6: break
    return q
