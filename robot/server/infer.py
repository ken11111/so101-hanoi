#!/usr/bin/env python3
"""モデルの推論(2026-12-10)。標準入力に JSON を 1 行ずつ受け、標準出力に 1 行ずつ返す。腕には触らない
  {"cmd":"load","dir":"models/g3g"}
  {"cmd":"start","piece":"ring_s","src":-60,"dst":60,"src_level":2,"dst_level":0}
  {"cmd":"step","state":[6 個 rad]}  → {"action":[6 個 rad],"env":[10 個],"held":…,"end":…}
入力の作り方は、シミュレーションの so101_infer.py(--rel --ensemble 0.0 --repeat 2、FILT=ma=8、PERT=est=1)と同じにする"""
import json, math, os, sys
import numpy as np
PAN_X = 0.0388353; BASE_T = 0.015; H = 0.046; R_TRAIN = 0.28
RINGS = {'ring_l': 0.045, 'ring_m': 0.037, 'ring_s': 0.030}
EST_REL = {'ring_l': (0.0091, 0.0267, -0.0768), 'ring_m': (0.0051, 0.0263, -0.0771), 'ring_s': (0.0011, 0.0227, -0.0591)}   # 手から見たコマの位置[m]。シミュレーションで測った値。実機で測り直す
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])
CHAIN = [(j['name'], np.array(j['xyz']), _rpy(*j['rpy']), np.array(j['axis']) if j['type'] == 'revolute' else None) for j in json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'kin.json')))]
def fk(q):
    T = np.eye(4); qd = dict(zip(ARM, q))
    for n, xyz, R, ax in CHAIN:
        A = np.eye(4); A[:3, :3] = R; A[:3, 3] = xyz; T = T @ A
        if ax is not None:
            a = ax / np.linalg.norm(ax); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]]); t = qd[n]
            B = np.eye(4); B[:3, :3] = np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K; T = T @ B
    return T
def polar(x, y): return [math.atan2(y, x - PAN_X), math.hypot(x - PAN_X, y)]
def rod(deg): a = math.radians(deg); return PAN_X + R_TRAIN * math.cos(a), R_TRAIN * math.sin(a)
class Ensemble:
    """ACTTemporalEnsembler と同じ(係数 c)"""
    def __init__(s, c, n): s.w = np.exp(-c * np.arange(n)); s.cs = np.cumsum(s.w); s.n = n; s.a = None
    def update(s, x):
        if s.a is None: s.a = x.astype(np.float64).copy(); s.k = np.ones(s.n, int)
        else:
            s.a = (s.a * s.cs[s.k - 1][:, None] + x[:-1] * s.w[s.k][:, None]) / s.cs[s.k][:, None]; s.k = np.minimum(s.k + 1, s.n)
            s.a = np.vstack([s.a, x[-1:]]); s.k = np.append(s.k, 1)
        out, s.a, s.k = s.a[0], s.a[1:], s.k[1:]; return out
class Model:
    def __init__(s, d):
        import onnxruntime as ort
        s.info = json.load(open(os.path.join(d, 'model.json'), encoding='utf-8')); o = ort.SessionOptions(); o.intra_op_num_threads = 4; o.log_severity_level = 3
        s.net = ort.InferenceSession(os.path.join(d, s.info['file']), o, providers=['CPUExecutionProvider'])
        shp = {i.name: i.shape for i in s.net.get_inputs()}
        if shp.get('state') != [1, 6] or shp.get('env') != [1, 10] or s.net.get_outputs()[0].shape != [1, 32, 6]: raise ValueError(f'入力か出力の形が違う: {shp}')
        s.c = s.info['settings']; s.predict(np.zeros(6), np.zeros(10))
        if s.c['r_rod'] != R_TRAIN: raise ValueError('棒の距離が違う')
    def predict(s, st, env): return s.net.run(None, {'state': np.asarray(st, np.float32)[None], 'env': np.asarray(env, np.float32)[None]})[0][0]
    def start(s, piece, src, dst, src_level, dst_level):
        s.piece, s.tick, s.top, s.q_prev = piece, 0, 0, None; s.ens = Ensemble(s.c['ensemble'], 32); s.act = None; s.obs = []
        gx, gy = rod(dst); s.goal = polar(gx, gy) + [BASE_T + dst_level * H]; s.gxy = (gx, gy)
        s.cur = (*rod(src), BASE_T + src_level * H); s.open = s.held = s.inn = s.done = False; s.gp = None
        th, r = polar(*s.cur[:2]); a0 = math.radians(round(math.degrees(th) / 60) * 60); s.so = [r - R_TRAIN, r * (th - a0)]
    def env(s, pos):
        s.obs.append(tuple(pos)); x, y, z = np.mean(s.obs[-s.c['ma']:], axis=0)
        return np.array(polar(x, y) + [z] + list(s.goal) + [s.tick * s.c['dt'], RINGS[s.piece] / 2] + s.so, np.float32)
    def estimate(s, st):
        gd = math.degrees(st[5]); s.open |= gd > 60; s.held |= s.open and gd < 50
        if s.held and not s.inn and s.gp is not None and abs(gd - s.gp) < 0.2: s.inn = True
        if s.held and gd > 60 and not s.done: s.done = True; s.cur = (*s.gxy, s.goal[2])
        if s.inn and not s.done: T = fk(st[:5]); s.cur = tuple(T[:3, :3] @ np.array(EST_REL[s.piece]) + T[:3, 3])
        s.gp = gd; return s.cur
    def step(s, st, pos=None):
        st = np.asarray(st, np.float64); env = s.env(s.estimate(st) if pos is None else pos)
        if s.act is None or s.tick % s.c['repeat'] == 0: s.act = s.ens.update(s.predict(st, env))
        s.tick += 1; ph = fk(st[:5])[:3, 3]; q = np.degrees(st[:5]); still = s.q_prev is None or np.abs(q - s.q_prev).max() < s.c['end_still_deg']; s.q_prev = q
        top = math.degrees(st[5]) > 60 and ph[2] > s.c['end_z'] and math.hypot(ph[0] - s.gxy[0], ph[1] - s.gxy[1]) < 0.12 and still
        s.top = s.top + 1 if top else 0; t = s.tick * s.c['dt']
        return dict(action=[float(x) for x in s.act], env=[float(x) for x in env], held=bool(s.held and not s.done), t=round(t, 2), end=bool(t > 10 and s.top >= 10), timeout=bool(t >= s.c['timeout']))
def main():
    m = None; sys.stdout.reconfigure(encoding='utf-8', newline='\n'); sys.stdin.reconfigure(encoding='utf-8')
    for line in sys.stdin:
        try:
            d = json.loads(line); c = d['cmd']
            if c == 'load': m = Model(d['dir']); r = dict(ok=True, info=m.info)
            elif c == 'start': m.start(d['piece'], d['src'], d['dst'], d['src_level'], d['dst_level']); r = dict(ok=True)
            elif c == 'step': r = m.step(d['state'])
            else: raise ValueError(c)
        except Exception as e: r = dict(error=f'{type(e).__name__}: {e}')
        print(json.dumps(r, ensure_ascii=False), flush=True)
if __name__ == '__main__': main()
