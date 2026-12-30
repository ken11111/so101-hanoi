#!/usr/bin/env python3
"""[so101_gz 用] 公式の URDF(so101_new_calib_orig.urdf。SO-ARM100 リポジトリ、Apache 2.0)から、Gazebo(Ignition Fortress)用の URDF を作る。
  変えること: 世界に固定するリンクを足す / 部品の形のパスを、コンテナの中の絶対パスにする / 当たりの形を、見た目の STL から
  単純な箱に置き換える(ハンドは config/jaw_boxes.json。MuJoCo 版の当たりを輪切りにしたもの。腕は config/arm_boxes.json。部品を囲む箱) / 関節の力と速さの上限を
  STS3215 に合わせる / 関節の減衰と摩擦(MuJoCo 版の値)/ ros2_control と Gazebo のプラグイン。
  使い方: python3 gen_urdf.py > so101_gz.urdf
"""
import json, sys, xml.etree.ElementTree as ET
HERE = '/workspace/pick180/so101_gz'
EFFORT, VEL = 2.94, 4.7           # [N·m]、[rad/s]。MuJoCo 版の forcerange と、STS3215 の無負荷の速さ(約 0.22 秒/60°)
MU = 1.0                          # ハンドの当たりの摩擦
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
t = ET.parse(f'{HERE}/so101_new_calib_orig.urdf' if len(sys.argv) < 2 else sys.argv[1]); r = t.getroot()
r.set('name', 'so101')
for tr in r.findall('transmission'): r.remove(tr)
for link in r.findall('link'):
    for c in link.findall('collision'): link.remove(c)
for m in r.iter('mesh'):
    m.set('filename', f'file://{HERE}/' + m.get('filename'))
for j in r.findall('joint'):
    lim = j.find('limit')
    if lim is not None:
        lim.set('effort', str(EFFORT)); lim.set('velocity', str(VEL))
        ET.SubElement(j, 'dynamics', damping='0.6', friction='0.052')
links = {l.get('name'): l for l in r.findall('link')}
jb = json.load(open(f'{HERE}/config/jaw_boxes.json')); ab = json.load(open(f'{HERE}/config/arm_boxes.json'))
for i, (ln, p, s, kind) in enumerate([(b[0], b[1], b[2], 'jaw') for b in jb] + [(b[0], b[1], b[2], 'arm') for b in ab]):
    c = ET.SubElement(links[ln], 'collision', name=f'{kind}_{i}')
    ET.SubElement(c, 'origin', xyz=' '.join(map(str, p)), rpy='0 0 0')
    ET.SubElement(ET.SubElement(c, 'geometry'), 'box', size=' '.join(map(str, s)))
# 世界に固定する
w = ET.Element('link', name='world'); r.insert(0, w)
fj = ET.Element('joint', name='world_fixed', type='fixed'); ET.SubElement(fj, 'parent', link='world'); ET.SubElement(fj, 'child', link='base_link')
ET.SubElement(fj, 'origin', xyz='0 0 0', rpy='0 0 0'); r.insert(1, fj)
# ros2_control
rc = ET.SubElement(r, 'ros2_control', name='so101_gz', type='system')
ET.SubElement(ET.SubElement(rc, 'hardware'), 'plugin').text = 'ign_ros2_control/IgnitionSystem'
for n in ARM + ['gripper']:
    j = ET.SubElement(rc, 'joint', name=n)
    ci = ET.SubElement(j, 'command_interface', name='position')
    for k in ('position', 'velocity', 'effort'): ET.SubElement(j, 'state_interface', name=k)
    ET.SubElement(j.find("state_interface[@name='position']"), 'param', name='initial_value').text = '0.0'
g = ET.SubElement(r, 'gazebo')
pl = ET.SubElement(g, 'plugin', filename='libign_ros2_control-system.so', name='ign_ros2_control::IgnitionROS2ControlPlugin')
ET.SubElement(pl, 'parameters').text = f'{HERE}/config/controllers.yaml'
for ln in ('gripper_link', 'moving_jaw_so101_v1_link'):
    gr = ET.SubElement(r, 'gazebo', reference=ln)
    ET.SubElement(gr, 'mu1').text = str(MU); ET.SubElement(gr, 'mu2').text = str(MU)
ET.indent(t, '  ')
sys.stdout.write('<?xml version="1.0"?>\n<!-- gen_urdf.py で作った。元: SO-ARM100 の Simulation/SO101/so101_new_calib.urdf(Apache 2.0)。直接書き換えない -->\n' + ET.tostring(r, encoding='unicode') + '\n')
