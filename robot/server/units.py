"""LeRobot(腕 度、ハンド 0〜100 %)と、モデル・シミュレーションの角度(度)の変換(2026-12-10)
- ハンド: 0 %(閉じきり)= −10°。図面でも、指先が触れ合うのは −10° 付近。1 % の角度は、原点合わせで動かした範囲(サーボの目盛り)から決める。実物は約 126°(図面の 110° より広い)
- LeRobot の 0° は「校正で動かした範囲の真ん中」なので、シミュレーションの 0° とずれうる。sign・offset で合わせる(実機で測って決める)"""
G_MIN, G_MAX = -10.0, 100.0
def pct_to_deg(p, span=G_MAX - G_MIN): return G_MIN + span * p / 100.0
def deg_to_pct(d, span=G_MAX - G_MIN): return 100.0 * (d - G_MIN) / span
class Calib:
    """シミュレーションの角度 = sign × LeRobot の角度 + offset(腕の 5 関節)"""
    def __init__(s, sign=(1,) * 5, offset=(0.0,) * 5, span=G_MAX - G_MIN): s.sign, s.offset, s.span = list(sign), list(offset), span
    def to_sim(s, v): return [g * x + o for g, x, o in zip(s.sign, v, s.offset)] + [pct_to_deg(v[5], s.span)]
    def to_robot(s, v): return [(x - o) / g for g, x, o in zip(s.sign, v, s.offset)] + [deg_to_pct(v[5], s.span)]
