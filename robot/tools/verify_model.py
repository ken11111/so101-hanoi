#!/usr/bin/env python3
"""ONNX の推論が、シミュレーションの記録(モデルが実際に出した指令)と同じかを比べる。
  PYTHONPATH=.tools python tools/verify_model.py <models/g3g> <traces の g3g の _-60_60 などのフォルダ>..."""
import sys, csv, glob, os, time, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'server')); import infer as I
m = I.Model(sys.argv[1]); E = []; T = []; worst = ('', 0); ex = []; ends = []
for d in sys.argv[2:]:
    for f in sorted(glob.glob(d + '/trial*_move?.csv')):
        rows = [[float(x) for x in r] for r in list(csv.reader(open(f)))[1:]]
        if not rows: continue
        k = int(f[-5]); p = ['ring_s', 'ring_m', 'ring_s', 'ring_l', 'ring_s', 'ring_m', 'ring_s'][k - 1]; m.start(p, 0, 0, 0, 0); i0 = {'ring_l': 19, 'ring_m': 22, 'ring_s': 25}[p]
        x, y = rows[0][i0:i0 + 2]; th, r = I.polar(x, y); a0 = np.radians(round(np.degrees(th) / 60) * 60); m.so = [r - I.R_TRAIN, r * (th - a0)]
        for q in rows:
            m.goal = q[10:13]; st = np.array(q[1:7]); env = np.array(q[7:13] + [q[0], I.RINGS[p] / 2] + m.so, np.float32)
            t = time.time()
            if m.act is None or m.tick % 2 == 0: m.act = m.ens.update(m.predict(st, env)); T.append((time.time() - t) * 1e3)
            m.tick += 1; e = np.degrees(np.abs(m.act - np.array(q[13:19]))); E.append(e)
            if e.max() > worst[1]: worst = (f'{os.path.basename(d)}/{os.path.basename(f)} t={q[0]}', e.max())
E = np.array(E); print(f'{len(E)} 周期: 差[度] 中央 {np.median(E):.4f}、99.9 % 点 {np.percentile(E, 99.9):.4f}、最大 {E.max():.4f}({worst[0]})。推論 中央 {np.median(T):.1f} ms 最大 {max(T):.1f} ms')
