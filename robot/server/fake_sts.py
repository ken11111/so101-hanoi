"""模擬のサーボ 6 個。実機と同じ通信(バイト)でやり取りする。実機用のプログラムと原点合わせの画面を、腕なしで試すためのもの"""
import math, time
from arm_sts import sm, to_sm, u16, packet, MODEL
SPAN = [220, 200, 193, 190, 320, 110]      # 動ける範囲(度)
class Servo:
    def __init__(s, k):
        m = s.m = bytearray(90); s.k = k; s.set(3, MODEL); m[5] = k + 1; s.set(11, 4095); m[13], m[14], m[15] = 70, 140, 40; s.set(16, 1000); m[21], m[22] = 32, 32; s.set(48, 1000); m[62], m[63] = 120, 30; m[55] = 1
        s.c = 900 + 500 * k; s.pos = float(s.c)      # サーボの中の本当の位置(原点の補正の前)
    def set(s, a, v): s.m[a:a + 2] = v.to_bytes(2, 'little')
    def home(s): return sm(u16(s.m, 31), 11)
    def step(s, dt, hand, t):
        half = SPAN[s.k] * 4096 / 360 / 2; p0 = s.pos
        if s.m[40] == 1: g = min(max(u16(s.m, 42), u16(s.m, 9)), u16(s.m, 11)); d = (g + s.home() - s.c + 2048) % 4096 - 2048 + s.c - s.pos; s.pos += d * (1 - math.exp(-dt / .1))
        elif hand: s.pos += (s.c + half * math.sin(t * 1.3 + s.k) - s.pos) * min(1, dt * 8)
        s.pos = min(max(s.pos, s.c - half), s.c + half); s.set(56, int(round(s.pos) - s.home()) % 4096); s.set(58, to_sm(int((s.pos - p0) / dt) if dt > 0 else 0, 15))
class FakePort:
    def __init__(s): s.s = [Servo(k) for k in range(6)]; s.t = time.perf_counter(); s.out = b''; s.hand = False; s.dead = False; s.drop = 0; s.log = []
    def reset_input_buffer(s): s.out = b''
    def close(s): pass
    def read(s, n): r, s.out = s.out[:n], s.out[n:]; return r
    def write(s, b):
        now = time.perf_counter(); [x.step(now - s.t, s.hand, now) for x in s.s]; s.t = now
        if s.dead: return len(b)
        if s.drop > 0: s.drop -= 1; return len(b)
        assert b[:2] == b'\xff\xff' and ~sum(b[2:-1]) & 255 == b[-1]
        i, ins, par = b[2], b[4], b[5:-1]; one = [x for x in s.s if x.m[5] == i]
        if ins == 0x82: s.out = b''.join(s._rep(s.s[k - 1], s.s[k - 1].m[par[0]:par[0] + par[1]]) for k in par[2:])
        elif ins == 0x83:
            for j in range(2, len(par), par[1] + 1): s._w(s.s[par[j] - 1], par[0], par[j + 1:j + 1 + par[1]])
        elif one and ins == 1: s.out = s._rep(one[0], b'')
        elif one and ins == 2: s.out = s._rep(one[0], one[0].m[par[0]:par[0] + par[1]])
        elif one and ins == 3: s._w(one[0], par[0], par[1:]); s.out = s._rep(one[0], b'')
        elif i == 254 and ins == 1: s.out = b''.join(s._rep(x, b'') for x in s.s)
        return len(b)
    def _w(s, x, a, d):
        s.log.append((x.m[5], a, int.from_bytes(d, 'little')))
        if a < 40 and x.m[55] == 1: return            # 鍵がかかっている間は、残る値は書けない
        x.m[a:a + len(d)] = d; x.step(0, False, 0)
    @staticmethod
    def _rep(x, d): return packet(x.m[5], 0, bytes(d))
    def power_cycle(s):
        for x in s.s: x.m[40] = 0; x.m[55] = 1; x.m[42:44] = b'\0\0'
