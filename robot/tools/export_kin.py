#!/usr/bin/env python3
"""シミュレーションの URDF から、腕の位置の計算に要る値だけを server/kin.json に書く。 python3 tools/export_kin.py <urdf>"""
import sys, json, xml.etree.ElementTree as ET
r = ET.parse(sys.argv[1]).getroot(); by = {j.find('child').get('link'): j for j in r.findall('joint')}; out = []; l = 'gripper_link'; f = lambda s: [float(v) for v in s.split()]
while l in by:
    j = by[l]; o = j.find('origin'); a = j.find('axis'); out.append(dict(name=j.get('name'), type=j.get('type'), xyz=f(o.get('xyz', '0 0 0')), rpy=f(o.get('rpy', '0 0 0')), axis=f(a.get('xyz')) if a is not None else None)); l = j.find('parent').get('link')
json.dump(out[::-1], open('server/kin.json', 'w'), indent=1)
