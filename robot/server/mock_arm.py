"""模擬の腕。指令に遅れて着く(時定数 tau)だけ。実機の代わりに、サーバーと GUI を試すためのもの"""
import math
class MockArm:
    name = 'mock'
    def __init__(s, start=(0.0, -98.5, 94.5, 34.4, 0.0, 95.0), tau=0.10, sag=None):
        s.sag = sag; s.q = list(start); s.goal = list(start); s.v = [0.0] * 6; s.tau = tau; s.torque = False; s.stuck = False; s.dead = False; s.t = None; s.temp = [30.0] * 6
    def read(s, now):
        if s.dead: raise IOError('通信が切れた')
        if s.t is not None and now > s.t:
            dt = now - s.t; q0 = list(s.q)
            if s.torque and not s.stuck: k = 1 - math.exp(-dt / s.tau); s.q = [q + ((g - q) if s.sag is None else math.copysign(max(abs(d) - s.sag[1][i], 0), d) if (d := g - s.sag[0][i] - q) else 0) * k for i, (q, g) in enumerate(zip(s.q, s.goal))]      # sag = (重さで下がる角度, 摩擦で届かない角度)。試験用
            s.v = [(a - b) / dt for a, b in zip(s.q, q0)]; s.temp = [min(60, x + dt * (0.004 * abs(v) ** .5 if s.torque else -0.002)) for x, v in zip(s.temp, s.v)]
        s.t = now; return list(s.q)
    def telemetry(s):
        """値は作り物"""
        load = [(5 + abs(v) * .3) * (1 if v >= 0 else -1) if s.torque else 0.0 for v in s.v]
        return dict(speed=list(s.v), load=load, current=[abs(x) * 8 for x in load], voltage=[12.0] * 6, temp=list(s.temp), status=[0] * 6)
    def write(s, deg):
        if s.dead: raise IOError('通信が切れた')
        s.goal = list(deg)
    def set_torque(s, on): s.torque = on
