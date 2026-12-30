"""MuJoCo 版(Menagerie)のハンドの当たりの形(凸な部品 3つ)を、指の長さの向きに輪切りにして、箱の並びに置き換える。
出力: (リンク, 中心 xyz, 大きさ xyz)[m]。リンクの座標は URDF の gripper_link / moving_jaw_so101_v1_link と同じ(原点と向きが一致することを確かめた)。"""
import mujoco, numpy as np, json
M = mujoco.MjModel.from_xml_path('mujoco_menagerie/robotstudio_so101/so101.xml'); D = mujoco.MjData(M)
mujoco.mj_kinematics(M, D)
def verts(g, body):
    m = M.geom_dataid[g]; a, n = M.mesh_vertadr[m], M.mesh_vertnum[m]
    w = D.geom_xpos[g] + M.mesh_vert[a:a + n] @ D.geom_xmat[g].reshape(3, 3).T
    return (w - D.xpos[body]) @ D.xmat[body].reshape(3, 3)
out = []
for bname, link, ax in [('gripper', 'gripper_link', 2), ('moving_jaw_so101_v1', 'moving_jaw_so101_v1_link', 1)]:
    b = M.body(bname).id
    for g in range(M.ngeom):
        if M.geom_bodyid[g] != b or M.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or M.geom_contype[g] == 0: continue
        v = verts(g, b); lo, hi = v[:, ax].min(), v[:, ax].max(); edges = np.linspace(lo, hi, max(2, int(np.ceil((hi - lo) / 0.008))) + 1)
        print(bname, M.mesh(M.geom_dataid[g]).name, '範囲', np.round(v.min(0) * 1000, 1), np.round(v.max(0) * 1000, 1))
        # 部品の三角形の辺を細かく分けた点で輪切りにする(頂点が少ない部品でも、どの輪にも点が入るように)
        m = M.geom_dataid[g]; fa, fn = M.mesh_faceadr[m], M.mesh_facenum[m]; F = M.mesh_face[fa:fa + fn]
        P = []
        for f in F:
            a, b2, c = v[f[0]], v[f[1]], v[f[2]]
            for u in np.linspace(0, 1, 9):
                for w in np.linspace(0, 1 - u, max(1, int((1 - u) * 8)) + 1):
                    P.append(a + u * (b2 - a) + w * (c - a))
        P = np.array(P)
        for e0, e1 in zip(edges[:-1], edges[1:]):
            s = P[(P[:, ax] >= e0 - 1e-6) & (P[:, ax] <= e1 + 1e-6)]
            if len(s) < 3: print('点がない輪', e0, e1); continue
            mn, mx = s.min(0), s.max(0); mn[ax], mx[ax] = e0, e1
            out.append((link, ((mn + mx) / 2).round(5).tolist(), np.maximum(mx - mn, 0.001).round(5).tolist()))
    for g in range(M.ngeom):        # MuJoCo の箱(手のひら、固定の指の内側、指先)はそのまま使う
        if M.geom_bodyid[g] == b and M.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX and M.geom_contype[g]:
            R = D.geom_xmat[g].reshape(3, 3); Rb = D.xmat[b].reshape(3, 3); p = (D.geom_xpos[g] - D.xpos[b]) @ Rb
            Rl = Rb.T @ R
            if not np.allclose(abs(Rl), np.eye(3), atol=1e-6): print('回った箱は飛ばす', M.geom(g).name); continue
            out.append((link, p.round(5).tolist(), (2 * abs(Rl) @ M.geom_size[g]).round(5).tolist()))
print(len(out), '個'); json.dump(out, open('jaw_boxes.json', 'w'), indent=0)
for o in out: print(o)
