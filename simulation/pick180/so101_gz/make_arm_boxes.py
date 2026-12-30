#!/usr/bin/env python3
"""[so101_gz 用] 腕の当たりの形: 見た目の STL の部品ごとに、リンクの座標で囲む箱を作る(config/arm_boxes.json)。
  土台(base_link)は付けない(元の README でも外してある。世界に固定するので当たる相手がない)。
  ハンドの 2つのリンクは、指(wrist_roll_follower、moving_jaw)を付けない(指の間がふさがるため。指は jaw_boxes.json)。
  使い方(コンテナの中): python3 make_arm_boxes.py
"""
import json, math, struct, xml.etree.ElementTree as ET, numpy as np
HERE = '/workspace/pick180/so101_gz'
SKIP_LINK = {'base_link', 'world'}; SKIP_MESH = {'wrist_roll_follower_so101_v1.stl', 'moving_jaw_so101_v1.stl'}
def stl(path):
    b = open(path, 'rb').read()
    if b[:5] == b'solid' and b'facet' in b[:300]:
        return np.array([[float(v) for v in l.split()[1:4]] for l in b.decode(errors='ignore').splitlines() if l.strip().startswith('vertex')])
    n = struct.unpack('<I', b[80:84])[0]; a = np.frombuffer(b[84:84 + n * 50], dtype=np.uint8).reshape(n, 50)
    return np.frombuffer(a[:, 12:48].tobytes(), dtype='<f4').reshape(-1, 3).astype(float)
def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = map(lambda f: f, (math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])
out = []
for link in ET.parse(f'{HERE}/so101_new_calib_orig.urdf').getroot().findall('link'):
    if link.get('name') in SKIP_LINK: continue
    for v in link.findall('visual'):
        m = v.find('geometry/mesh'); f = m.get('filename').split('/')[-1]
        if f in SKIP_MESH: continue
        o = v.find('origin'); xyz = np.array([float(t) for t in o.get('xyz').split()]); R = rpy(*[float(t) for t in o.get('rpy').split()])
        P = stl(f'{HERE}/assets/{f}') @ R.T + xyz; mn, mx = P.min(0), P.max(0)
        out.append((link.get('name'), ((mn + mx) / 2).round(5).tolist(), (mx - mn).round(5).tolist(), f))
json.dump(out, open(f'{HERE}/config/arm_boxes.json', 'w'), indent=0)
for o in out: print(o[0], o[3], '中心', [round(x * 1000, 1) for x in o[1]], '大きさ', [round(x * 1000, 1) for x in o[2]])
