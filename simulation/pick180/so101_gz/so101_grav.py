"""[so101_gz 用] 止まった姿勢で、重さを支えるのに要る関節のトルク τ_g(q)[Nm](2026-12-07、PLAN.md「Adv2 の観点の抜けの確かめ」の 2)。
logs/dbg_dyn_load.py の重さの分(taug)と同じ式(質量・重心は URDF。動く指は gripper の角度で置く)。持ったコマは点の質量で足す。
  τ_k = Σ_(k より先の物 b) z_k · ((c_b − p_k) × m_b g),  g = (0, 0, 9.81)(上向きに支える力)。腕 5 関節ぶんを返す
so101_infer.py の PERT droop=<K>(サーボのたれ: 実際の角度 = 指令 − τ_g / K)で使う"""
import math, numpy as np, xml.etree.ElementTree as ET
import so101_kin as K
G = 9.81
_root = ET.parse(K.URDF).getroot(); INR = {}
for _l in _root.findall('link'):
    _i = _l.find('inertial')
    if _i is not None: INR[_l.get('name')] = (float(_i.find('mass').get('value')), np.array([float(v) for v in _i.find('origin').get('xyz').split()]))
CHILD = {j.get('name'): j.find('child').get('link') for j in _root.findall('joint')}
_jg = [j for j in _root.findall('joint') if j.get('name') == 'gripper'][0]
GO = np.eye(4); GO[:3, :3] = K.rpy(*[float(v) for v in _jg.find('origin').get('rpy', '0 0 0').split()]); GO[:3, 3] = [float(v) for v in _jg.find('origin').get('xyz').split()]
GAX = np.array([float(v) for v in _jg.find('axis').get('xyz').split()])
BODY_J = {'shoulder_link': 0, 'upper_arm_link': 1, 'lower_arm_link': 2, 'wrist_link': 3, 'gripper_link': 4, 'moving_jaw_so101_v1_link': 4}
def tau_g(q, qg=0.0, m_pay=0.0, c_pay=None):
    """q: 腕 5 関節[rad]、qg: ハンドの角度、m_pay: 持ったコマの質量[kg]、c_pay: そのコマの点(gripper_link から見た位置[m])"""
    T = np.eye(4); qd = dict(zip(K.ARM, q)); js = []; Lk = {}
    for name, typ, xyz, R, ax in K.CHAIN:
        A = np.eye(4); A[:3, :3] = R; A[:3, 3] = xyz; T = T @ A
        if typ == 'revolute': js.append((T[:3, 3].copy(), T[:3, :3] @ ax)); B = np.eye(4); B[:3, :3] = K.axis_rot(ax, qd[name]); T = T @ B
        Lk[CHILD[name]] = T.copy()
    B = np.eye(4); B[:3, :3] = K.axis_rot(GAX, qg); Lk['moving_jaw_so101_v1_link'] = Lk['gripper_link'] @ GO @ B
    pts = [(Lk[b][:3, :3] @ INR[b][1] + Lk[b][:3, 3], INR[b][0], kmax) for b, kmax in BODY_J.items()]
    if m_pay > 0: Tg = Lk['gripper_link']; pts.append((Tg[:3, :3] @ np.asarray(c_pay) + Tg[:3, 3], m_pay, 4))
    tau = np.zeros(5); gz = np.array([0.0, 0.0, G])
    for c, m, kmax in pts:
        for k in range(kmax + 1): p0, z = js[k]; tau[k] += z @ np.cross(c - p0, m * gz)
    return tau
