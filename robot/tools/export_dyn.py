#!/usr/bin/env python3
"""URDF から、重さの計算(server/dyn.json)と 3D の表示(gui/assets/arm.json)に要る値を書き出す。 python3 tools/export_dyn.py <so101_gz のフォルダ>(numpy が要る)
3D の形は、STL を 8 mm の格子にまとめて軽くする"""
import sys, os, json, xml.etree.ElementTree as ET, numpy as np
sys.path.insert(0, 'server'); G = sys.argv[1]; r = ET.parse(G + '/so101_gz.urdf').getroot(); f = lambda s: [float(v) for v in s.split()]
from math import cos as C, sin as S
def rpy(a): x, y, z = a; return np.array([[C(z)*C(y), C(z)*S(y)*S(x)-S(z)*C(x), C(z)*S(y)*C(x)+S(z)*S(x)], [S(z)*C(y), S(z)*S(y)*S(x)+C(z)*C(x), S(z)*S(y)*C(x)-C(z)*S(x)], [-S(y), C(y)*S(x), C(y)*C(x)]])
J, done, todo = [], {'base_link'}, list(r.findall('joint'))
while True:
    n = [j for j in todo if j.find('parent').get('link') in done]
    if not n: break
    for j in n:
        o, a = j.find('origin'), j.find('axis'); J.append(dict(name=j.get('name'), parent=j.find('parent').get('link'), child=j.find('child').get('link'), xyz=f(o.get('xyz', '0 0 0')), rpy=f(o.get('rpy', '0 0 0')), axis=f(a.get('xyz')) if j.get('type') == 'revolute' else None)); done.add(J[-1]['child']); todo.remove(j)
M = {l.get('name'): [float(l.find('inertial/mass').get('value')), f(l.find('inertial/origin').get('xyz'))] for l in r.findall('link') if l.find('inertial') is not None}
json.dump(dict(joints=J, mass=M), open('server/dyn.json', 'w'), indent=0)
def stl(p): b = open(p, 'rb').read(); n = int.from_bytes(b[80:84], 'little'); return np.frombuffer(b, dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]), count=n, offset=84)['v'].reshape(-1, 3, 3).astype(float)
GR = .008; out = []; total = 0
for l in r.findall('link'):
    for v in l.findall('visual'):
        o = v.find('origin'); m = v.find('geometry/mesh')
        if m is None: continue
        sc = np.array(f(m.get('scale', '1 1 1'))); t = (stl(G + '/assets/' + m.get('filename').split('/')[-1]) * sc) @ rpy(f(o.get('rpy', '0 0 0'))).T + np.array(f(o.get('xyz', '0 0 0')))
        q = np.round(t / GR).astype(int); k = ~((q[:, 0] == q[:, 1]).all(1) | (q[:, 1] == q[:, 2]).all(1) | (q[:, 0] == q[:, 2]).all(1)); q = q[k]
        s = {tuple(sorted(map(tuple, x))): x for x in q}; t = np.array(list(s.values())) * GR
        out.append(dict(link=l.get('name'), motor='sts3215' in m.get('filename'), tri=[round(float(x), 3) for x in t.reshape(-1)])); total += len(t)
os.makedirs('gui/assets', exist_ok=True); json.dump(dict(joints=[dict(name=j['name'], parent=j['parent'], child=j['child'], xyz=j['xyz'], rot=rpy(j['rpy']).reshape(-1).round(9).tolist(), axis=j['axis']) for j in J], parts=out), open('gui/assets/arm.json', 'w')); print('三角形', total, [(x['link'], len(x['tri']) // 9) for x in out])
