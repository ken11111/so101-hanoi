"""python server/test_server.py — 腕なしで、安全の仕組み・記録・推論を確かめる"""
import csv, math, os, shutil, sys, tempfile, time, json, threading, unittest, urllib.request, urllib.error
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from safety import Safety, Assist, Config; from units import pct_to_deg, deg_to_pct, Calib; from mock_arm import MockArm; import server as SV, lift
from model import moves7
Z = [0.0] * 6; ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
def run(s, arm, t, sec, tgt=None, hz=50, src='m'):
    out = []
    for _ in range(int(sec * hz)):
        t += 1 / hz
        if tgt: s.command(tgt, src, t)
        try: p = arm.read(t); tr = t
        except IOError: p, tr = None, -1e9
        c = s.step(p, tr, t)
        if c is not None and not arm.dead: arm.write(c)
        out.append((t, list(c) if c else None))
    return t, out
def ready(slow=False):
    s, a = Safety(), MockArm(Z); s.slow = slow; a.write(s.arm_on(a.read(0))); a.set_torque(True); return s, a
class T(unittest.TestCase):
    def test_速さ(self):
        for slow, lim in ((True, 20), (False, 90)):
            s, a = ready(slow); _, o = run(s, a, 0, 1, [60, 0, 0, 0, 0, 0]); v = [abs(y[1][0] - x[1][0]) * 50 for x, y in zip(o, o[1:])]
            self.assertLessEqual(max(v), lim + 1e-6); self.assertGreater(max(v), lim - 1)
    def test_範囲(self):
        s, a = ready(); run(s, a, 0, 3, [999, -999, 0, 0, 0, 0]); self.assertEqual(s.target[:2], [109, -99]); self.assertLessEqual(a.q[0], 109)
    def test_変な値(self):
        s, _ = ready()
        for v in ([1] * 5, [float('nan')] + Z[1:], [float('inf')] + Z[1:], ['1'] + Z[1:], [True] + Z[1:]): self.assertRaises(ValueError, s.command, v, 'm', 0)
    def test_指令が途切れたら止まる(self):
        s, a = ready(); t, _ = run(s, a, 0, .5, [60, 0, 0, 0, 0, 0]); t, _ = run(s, a, t, .5); self.assertEqual((s.state, s.reason), ('STOPPED', '指令が途切れた'))
        q = a.q[0]; run(s, a, t, 1); self.assertLess(abs(a.q[0] - q), 1); self.assertRaises(ValueError, s.command, Z, 'm', t)
    def test_当たったら止まる(self):
        s, a = ready(); a.stuck = True; run_ok = False
        try: run(s, a, 0, 2, [60, 0, 0, 0, 0, 0])
        except ValueError: run_ok = True
        self.assertTrue(run_ok); self.assertIn('離れすぎ', s.reason)
    def test_通信が切れたら止まる(self):
        s, a = ready(); t, _ = run(s, a, 0, .2, [10] + Z[1:]); a.dead = True
        with self.assertRaises(ValueError): run(s, a, t, 1, [10] + Z[1:])
        self.assertIn('読めない', s.reason)
    def test_握っても止まらない(self):
        s, a = ready(); s.cmd[5] = 60; s.step(Z, 0, 0); s.step(Z, 1, 1); self.assertEqual(s.state, 'HOLD')
    def grip(self):      # 10° のコマを握った形(指令 −9°、実際 10°)
        s, a = ready(); q = Z[:5] + [10.0]; s.cmd[5] = -9.0
        for k in range(20): s.step(q, k / 50, k / 50)
        return s, q
    def test_停止しても握ったまま(self):
        s, q = self.grip(); q[0] = 3.0; s.stop('停止ボタン', q); self.assertEqual(s.cmd, [3, 0, 0, 0, 0, -9]); s.stop('もう一度', Z); self.assertEqual(s.step(q, 1, 1)[5], -9); s.clear(); self.assertEqual(s.step(q, 1.02, 1.02)[5], -9)
    def test_閉じる途中ならそこで止まる(self):
        for v in (20, 100):      # 「ゆっくり」の 20°/秒 と、速いとき
            s, _ = ready(); s.cmd[5] = -9.0; g = 60.0
            for k in range(20): g -= v / 50; s.step(Z[:5] + [g], k / 50, k / 50)
            s.stop('x', Z[:5] + [g]); self.assertEqual(s.cmd[5], g, v)
        s, _ = ready(); s.cmd[5] = -9.0; s.step(Z[:5] + [10.0], 0, 0); s.stop('x', Z[:5] + [10.0]); self.assertEqual(s.cmd[5], 10)      # 動いていないと分かるまでは、力を抜く側
        s, q = self.grip(); s.cmd[5] = 30.0; s.stop('x', q); self.assertEqual(s.cmd[5], 10)                                     # 開く途中
    def test_自動で止まっても握ったまま(self):
        s, q = self.grip(); s.command(Z[:5] + [-9.0], 'm', .4); s.step(q, .45, .45); s.step(q, .8, .8); self.assertEqual((s.reason, s.cmd[5]), ('指令が途切れた', -9))
    def test_ハンドを開く(self):
        for first in (True, False):      # 停止してから / いきなり
            s, q = self.grip()
            if first: s.stop('停止ボタン', q)
            s.open_hand(q); self.assertEqual((s.state, s.cmd[5]), ('STOPPED', 10)); c = [s.step(q, 1 + k / 50, 1 + k / 50)[5] for k in range(100)]
            self.assertAlmostEqual(c[-1], 40); self.assertLessEqual(max(y - x for x, y in zip(c, c[1:])), 1.2 + 1e-6); self.assertEqual(s.cmd[:5], Z[:5])
        s.open_hand(Z[:5] + [95.0]); [s.step(q, 9 + k / 50, 9 + k / 50) for k in range(100)]; self.assertAlmostEqual(s.cmd[5], 99)      # 端まで
        self.assertRaises(ValueError, Safety().open_hand, Z)
    def test_操作は1人(self):
        s, _ = ready(); s.command(Z, 'gui', 0); self.assertRaises(ValueError, s.command, Z, 'model', 0); s.release('gui'); s.command(Z, 'model', 0)
    def test_周期が空いても飛ばない(self):
        s, a = ready(); s.step(Z, 0, 0); s.command([90] + Z[1:], 'm', 5); c = s.step(Z, 5, 5); self.assertLessEqual(c[0], 9.01)
    def test_トルクは今の角度から(self):
        s, a = Safety(), MockArm([30.0] + Z[1:]); a.goal = [-90.0] + Z[1:]; a.write(s.arm_on(a.read(0))); a.set_torque(True); a.read(1); self.assertAlmostEqual(a.q[0], 30)
    def test_届かない分を足す(self):
        sag = ([0, -2, -2, 0, 0, 0], [.1, 1.3, .8, .4, .1, 0])      # 実機 6a で測った値に近い
        for use in (False, True):
            s, a = Safety(), MockArm(Z, sag=sag); s.slow = False; a.write(s.arm_on(a.read(0))); a.set_torque(True); A = Assist(5.0 if use else 0.0); t, hi = 0, 0
            for g in ([0, -40, 30, 10, 0, 0], [0, 20, -10, 0, 0, 0], [30, -40, 30, -10, 0, 0]):
                for _ in range(250):
                    t += .02; s.command(g, 'm', t); p = a.read(t); c = s.step(p, t, t); a.write(A.apply(s.state, c, p, t, t)); hi = max(hi, *[abs(x) for x in A.bias])
                e = max(abs(x - y) for x, y in zip(g[:5], a.q)); (self.assertLess if use else self.assertGreater)(e, .6 if use else .9)
            self.assertLessEqual(hi, 5.0)
    def test_足すのは止まるまで(self):
        A = Assist(5.0)      # 動けない腕: 上限まで足し、止まったら 0
        for k in range(400): o = A.apply('HOLD', [10.0] * 6, Z, k * .02, k * .02)
        self.assertEqual(o, [15.0] * 5 + [10.0]); self.assertEqual(A.apply('STOPPED', [10.0] * 6, Z, 8, 8), [10.0] * 6); self.assertEqual(A.bias, [0.0] * 5)
        b = []                # 角度が読めないときは増やさない
        for k in range(50): b.append(A.apply('HOLD', [10.0] * 6, Z, 8, 9 + k * .02)[0])
        self.assertEqual(max(b), 10.0)
    def test_動いている間の遅れは足さない(self):
        s, a = ready(); A = Assist(5.0); t = 0; hi = 0
        for k in range(100):
            t += .02; s.command([90, 0, 0, 0, 0, 0], 'm', t); p = a.read(t); c = s.step(p, t, t); a.write(A.apply(s.state, c, p, t, t)); hi = max(hi, abs(A.bias[0]))
        self.assertLess(hi, 1.5); self.assertLess(max(a.q[0], 0), 91.5)      # 1 周期ぶんの読みの遅れで、90°/s でも 1.3° ほどは足される
    def test_単位(self):
        self.assertEqual((pct_to_deg(0), pct_to_deg(100)), (-10, 100)); c = Calib((1, -1, 1, 1, 1), (2, 0, 0, 0, 0)); v = [1, 2, 3, 4, 5, 40]
        for x, y in zip(c.to_robot(c.to_sim(v)), v): self.assertAlmostEqual(x, y)
        self.assertEqual(c.to_sim(v)[:2], [3, -2])
class Http(unittest.TestCase):
    def setUp(s):
        s.kit = tempfile.mkdtemp(); [os.symlink(os.path.join(ROOT, x), os.path.join(s.kit, x)) for x in ('config', 'models')]; s.arm = MockArm(); s.c = SV.Controller(s.arm, s.kit); s.h = SV.make(s.c, 0); s.u = f'http://127.0.0.1:{s.h.server_port}'; threading.Thread(target=s.h.serve_forever, daemon=True).start(); time.sleep(.1)
    def tearDown(s): s.h.shutdown(); s.h.server_close(); s.c.close(); shutil.rmtree(s.kit)
    def wait(s, f, sec):
        t = time.time()
        while time.time() - t < sec:
            if f(s.st()): return True
            time.sleep(.05)
        return False
    def post(s, p, d, **hd):
        r = urllib.request.Request(s.u + p, json.dumps(d).encode(), {'Content-Type': 'application/json', **hd})
        try:
            with urllib.request.urlopen(r, timeout=3) as x: return x.status
        except urllib.error.HTTPError as e: e.close(); return e.code
    def st(s):
        with urllib.request.urlopen(s.u + '/v1/status', timeout=3) as r: return json.load(r)
    def test_流れ(s):
        s.assertEqual(s.post('/v1/target', {'deg': Z}), 409)                  # トルク前は動かない
        s.assertEqual(s.post('/v1/torque', {'on': True}), 200)
        for _ in range(20): s.assertEqual(s.post('/v1/target', {'deg': [10] + Z[1:], 'source': 'gui'}), 200); time.sleep(.05)
        j = s.st()['joints'][0]; s.assertGreater(j['present'], 5); s.assertEqual(j['target'], 10)
        s.assertEqual(s.post('/v1/stop', {'reason': 'ボタン'}), 200); s.assertEqual(s.st()['state'], 'STOPPED'); s.assertEqual(s.post('/v1/target', {'deg': Z}), 409)
        s.assertEqual(s.post('/v1/clear', {}), 200); s.assertEqual(s.st()['state'], 'HOLD')
    def test_途切れ(s):
        s.post('/v1/torque', {'on': True}); s.post('/v1/target', {'deg': [50] + Z[1:], 'source': 'gui'}); time.sleep(.6); s.assertEqual(s.st()['state'], 'STOPPED')
    def test_停止とハンド(s):
        s.assertEqual(s.post('/v1/hand/open', {}), 409); s.post('/v1/torque', {'on': True}); s.arm.goal[5] = s.arm.q[5] = 10.0; time.sleep(.1)
        s.c.safe.cmd[5] = -9.0; s.arm.stuck = True; s.arm.q[5] = 10.0; time.sleep(.5); s.assertEqual(s.post('/v1/stop', {}), 200); time.sleep(.2); j = s.st()['joints']; s.assertEqual((j[5]['cmd'], j[5]['present']), (-9, 10)); s.assertEqual(s.arm.goal[5], -9)
        s.arm.stuck = False; s.arm.q[5] = 10.0; s.c.safe.cmd[5] = -9.0
        s.assertEqual(s.post('/v1/hand/open', {}), 200); time.sleep(.2); s.assertEqual(s.post('/v1/stop', {}), 200); c = s.st()['joints'][5]['cmd']; time.sleep(.3); s.assertEqual(s.st()['joints'][5]['cmd'], c)      # 停止は、開くのも止める
        s.post('/v1/hand/open', {}); time.sleep(1.2); j = s.st(); s.assertEqual(j['state'], 'STOPPED'); s.assertGreater(j['joints'][5]['present'], 30)
    def test_断る(s):
        s.assertEqual(s.post('/v1/torque', {'on': True}, Origin='http://evil'), 403); s.assertEqual(s.post('/v1/torque', {'on': 1}), 409); s.assertEqual(s.post('/v1/x', {}), 404)
        s.assertEqual(s.post('/v1/torque', {'on': True}, Host='evil.com'), 403); s.assertEqual(s.post('/v1/torque', {'on': 'x' * 9000}), 413)
        s.post('/v1/torque', {'on': True}); s.assertEqual(s.post('/v1/target', {'deg': ['a'] * 6}), 409)
    def test_通信断(s):
        s.post('/v1/torque', {'on': True}); s.arm.dead = True; time.sleep(.6); s.assertEqual(s.st()['state'], 'STOPPED')
    P1 = dict(model='g3g', mode='one', piece='ring_s', src=-60, dst=60)
    def test_関節1つ(s):
        s.post('/v1/torque', {'on': True})
        for _ in range(10): s.assertEqual(s.post('/v1/jog', {'joint': 0, 'deg': 5, 'source': 'gui'}), 200); time.sleep(.05)
        s.post('/v1/release', {'source': 'gui'}); j = s.st()['joints']; s.assertGreater(j[0]['cmd'], 3); s.assertAlmostEqual(j[1]['cmd'], -98.5, 1); s.assertEqual(s.st()['state'], 'HOLD')
        for d in ({'joint': 6, 'deg': 1}, {'joint': True, 'deg': 1}, {'joint': 0, 'deg': float('nan')}, {'joint': 0}): s.assertEqual(s.post('/v1/jog', {**d, 'source': 'gui'}), 409, d)
    def test_記録(s):
        s.post('/v1/torque', {'on': True}); time.sleep(1.2); d = s.st()['data_dir']; s.c.f.flush(); R = list(csv.reader(open(d + '/motor.csv')))
        s.assertEqual(len(R[0]), 5 + 60 + 5 + 3 + 4 + 6 + 5 + 1 + 2 + 3 + 7 + 3 + 4 + 1 + 4 + 3 + 4 + 1); s.assertEqual({len(r) for r in R}, {121});      # T108: 上の口のずれ 1 列(cam_top_mm)      # T100: 試し B の 2 列(grip_d_mm・grip_dr_mm)・試し A の 2 列(probe_i・probe_dr_mm)、T94: 待つ間の奥行きの 3 列(hover_dep_mm・hover_dr_mm・hover_after_dep_mm)、      # T89: 待つ間の補正の 4 列(hover_e_mm・hover_delta_mm・hover_dt_mm・hover_after_delta_mm)、T87: sr_cam_dr_mm、T86: 探しの画像の 4 列(sr_cam_src・sr_cam_e_mm・sr_cam_delta_mm・sr_cam_dt_mm)、T85: 下ろし直しの画像の 3 列(retry_e_src・retry_e_mm・retry_dt_mm)、T84: カメラの確かめの 7 列(cam_after・cam_after_why・cam_img_age_s・cam_e_lat_mm・cam_e_dep_mm・cam_tilt_deg・cam_gap_mm)、T82: 下ろし直しの 3 列(retry_phase・retry_i・retry_m_pct)、T79: 放す前の確かめの 2 列(release_load_pct・release_guard)、T62: つかみ直し・握りの変わりの 4 列、T65: ずらしの 2 列
        s.assertGreater(len(R), 45); s.assertEqual(R[-1][2], 'HOLD'); s.assertTrue(os.path.exists(d + '/meta.json'))
    def test_推論を始めて止める(s):
        s.assertEqual(s.post('/v1/model/start', {}), 409); s.assertEqual(s.post('/v1/model/prepare', {**s.P1, 'model': '../x'}), 409); s.assertEqual(s.post('/v1/model/prepare', {**s.P1, 'dst': -60}), 409)
        s.assertEqual(s.post('/v1/model/prepare', s.P1), 200); s.assertTrue(s.wait(lambda j: j['model']['phase'] == 'ready', 20)); s.assertEqual(s.post('/v1/model/start', {}), 409)   # トルクなし・ゆっくり
        s.post('/v1/torque', {'on': True}); s.assertEqual(s.post('/v1/model/start', {}), 409); s.post('/v1/slow', {'on': False}); s.assertEqual(s.post('/v1/model/start', {}), 200)
        time.sleep(3); j = s.st(); s.assertEqual((j['state'], j['owner'], j['model']['phase']), ('MOVING', 'model', 'running'), j['reason']); s.assertGreater(j['joints'][0]['present'], 20)   # −60° の棒へ向かう(土台の関節は、棒の角度と符号が逆)
        s.assertEqual(s.post('/v1/jog', {'joint': 0, 'deg': 5, 'source': 'gui'}), 409)                                # 推論中は手で動かせない
        s.post('/v1/stop', {}); s.assertTrue(s.wait(lambda j: j['model']['phase'] == 'wait', 1)); j = s.st(); s.assertEqual(j['state'], 'STOPPED'); s.assertEqual(s.post('/v1/model/result', {'ok': False, 'note': 'x'}), 200)
        R = list(csv.reader(open(j['data_dir'] + '/episodes.csv'))); s.assertEqual(R[1][2:4] + R[1][10:], ['g3g', 'one', '停止ボタン', 'ng', 'x'])
        M = [r for r in csv.reader(open(j['data_dir'] + '/motor.csv')) if r[4] == 'model']; s.assertTrue(M and M[-1][5] != '')      # モデルの出力が、指令と別の列に残る
    def test_画面が落ちたら止まる(s):
        s.post('/v1/model/prepare', s.P1); s.wait(lambda j: j['model']['phase'] == 'ready', 20); s.post('/v1/torque', {'on': True}); s.post('/v1/slow', {'on': False})
        def ui(sec):
            t = time.time()
            while time.time() - t < sec: urllib.request.urlopen(s.u + '/v1/status?ui=1', timeout=3).read(); time.sleep(.05)
        ui(.2); s.assertEqual(s.post('/v1/model/start', {'gui': True}), 200); ui(2); s.assertEqual(s.st()['state'], 'MOVING')      # 画面が動いている間は続く
        t = time.time(); s.assertTrue(s.wait(lambda j: j['state'] == 'STOPPED', 2)); s.assertLess(time.time() - t, 1.4); s.assertEqual(s.st()['reason'], '画面の応答がない')
    def test_推論が固まったら止まる(s):
        s.post('/v1/model/prepare', s.P1); s.wait(lambda j: j['model']['phase'] == 'ready', 20); s.post('/v1/torque', {'on': True}); s.post('/v1/slow', {'on': False}); s.post('/v1/model/start', {}); time.sleep(1)
        import signal; s.c.model.inf.p.send_signal(signal.SIGSTOP); s.assertTrue(s.wait(lambda j: j['state'] == 'STOPPED', 1)); s.c.model.inf and s.c.model.inf.close()
    def test_試しは動かさない(s):
        s.post('/v1/model/prepare', {**s.P1, 'mode': 'dry'}); s.wait(lambda j: j['model']['phase'] == 'ready', 20); q = [x['present'] for x in s.st()['joints']]; s.assertEqual(s.post('/v1/model/start', {}), 200); time.sleep(1)
        j = s.st(); s.assertIsNotNone(j['joints'][0]['model']); s.assertEqual([x['present'] for x in j['joints']], q); s.assertEqual(j['state'], 'OFF'); s.post('/v1/model/abort', {}); s.assertTrue(s.wait(lambda j: j['model']['phase'] == 'ready', 1))
    def test_7手の順番(s):
        import model as M; m = M.moves7(-60, 60); s.assertEqual([x['piece'][-1] for x in m], list('smslsms')); s.assertEqual([x['dst_level'] for x in m], [0, 0, 1, 0, 0, 1, 2]); s.assertEqual(m[0]['src_level'], 2)
    def test_7手続けての準備と途中で止める(s):
        s.assertEqual(s.post('/v1/model/prepare', {**s.P1, 'mode': 'seven_auto'}), 200); s.assertTrue(s.wait(lambda j: j['model']['phase'] == 'ready', 20)); s.assertEqual(s.st()['model']['n'], 7)
        r = s.c.model; r.phase, r.why, r.k = 'running', '停止ボタン', 2; r._next(); j = s.st()['model']; s.assertEqual(j['phase'], 'idle'); s.assertIn('2 手目のあとで終わった', j['message'])
    def test_書けなくても動く(s):
        s.post('/v1/torque', {'on': True}); s.c.f.close(); time.sleep(.3); j = s.st(); s.assertIn('記録できない', j['log_error']); s.assertEqual(j['state'], 'HOLD')
        s.assertEqual(s.post('/v1/jog', {'joint': 0, 'deg': 5, 'source': 'g'}), 200); s.c.f = None
    def test_置く間に方策の時計を止める(s):      # (2026-12-13 段階 2、B-1)止める間も指令は送り続け(途切れで止まらない)、方策の時計は進まない
        s.post('/v1/model/prepare', s.P1); s.wait(lambda j: j['model']['phase'] == 'ready', 20); s.post('/v1/torque', {'on': True}); s.post('/v1/slow', {'on': False}); s.post('/v1/model/start', {}); time.sleep(1)
        s.c.place_pause = lambda now: 'hold'; time.sleep(.3); t0 = s.st()['model']['t']; time.sleep(1.0); j = s.st()
        s.assertEqual(j['state'], 'MOVING', j['reason']); s.assertEqual(j['model']['t'], t0); s.assertGreater(j['model']['paused'], 20)      # 推論の周期は 20 Hz
        del s.c.place_pause; time.sleep(.5); s.assertGreater(s.st()['model']['t'], t0); s.post('/v1/stop', {})
class Remote(unittest.TestCase):
    """(2026-12-13)ほかの PC からの読み取り。この PC のループバックでない番地で待ち、そこへつなぐ(相手の番地がループバックでなくなる)"""
    TOK = 'abcdefghijklmnop'
    def setUp(s):
        import socket; ip = [x for x in os.popen('hostname -I').read().split() if ':' not in x]
        if not ip: s.skipTest('ループバックでない番地がない')
        s.ip = ip[0]; s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/'); os.symlink(ROOT + '/models', s.kit + '/models')
        d = s.kit + '/data/20261213_094248'; os.makedirs(d + '/cam2'); open(d + '/motor.csv', 'w').write('a,b\n1,2\n'); open(d + '/cam2/1.jpg', 'wb').write(bytes(range(256)) * 40); open(s.kit + '/data/stand_check_1.png', 'wb').write(b'png')
        s.c = SV.Controller(MockArm(), s.kit, record=False); s.h = SV.make(s.c, 0, dict(listen=s.ip, allow={s.ip}, token=s.TOK), s.kit); s.u = f'http://{s.ip}:{s.h.server_port}'; threading.Thread(target=s.h.serve_forever, daemon=True).start(); time.sleep(.1)
    def tearDown(s): s.h.shutdown(); s.h.server_close(); s.c.close(); shutil.rmtree(s.kit)
    def get(s, p, tok=TOK, **hd):
        r = urllib.request.Request(s.u + p, headers={**({'X-So101-Token': tok} if tok else {}), **hd})
        try:
            with urllib.request.urlopen(r, timeout=3) as x: return x.status, x.read()
        except urllib.error.HTTPError as e: e.close(); return e.code, b''
    def test_合言葉と番地(s):
        s.assertEqual(s.get('/v1/status', None)[0], 403); s.assertEqual(s.get('/v1/status', 'x' * 16)[0], 403); s.assertEqual(s.get('/v1/status')[0], 200)
        s.assertEqual(s.get('/v1/status', Origin='http://evil')[0], 403); s.assertEqual(s.get('/v1/models')[0], 403)      # 状態と記録だけ
        s.assertEqual(s.get('/v1/status', Host='127.0.0.1')[0], 200)      # Host を偽っても、外からの読み取りとして扱う
    def test_外からは動かせない(s):
        for hd in ({}, {'Host': '127.0.0.1', 'X-So101-Token': s.TOK}):      # Host を偽っても、相手の番地で断る
            r = urllib.request.Request(s.u + '/v1/torque', json.dumps({'on': True}).encode(), {'Content-Type': 'application/json', **hd})
            try: urllib.request.urlopen(r, timeout=3); code = 200
            except urllib.error.HTTPError as e: code = e.code; e.close()
            s.assertEqual(code, 403, hd)
        s.assertEqual(s.c.safe.state, 'OFF')
    def test_台座はほかのPCから読むだけ(s):
        s.assertIn(s.get('/v1/stand')[0], (200, 409))      # 読める(この試しの画像は jpg でないので 409 か、読めれば 200)
        r = urllib.request.Request(s.u + '/v1/stand/ref', b'{}', {'Content-Type': 'application/json', 'X-So101-Token': s.TOK})
        try: urllib.request.urlopen(r, timeout=3); code = 200
        except urllib.error.HTTPError as e: code = e.code; e.close()
        s.assertEqual(code, 403); s.assertFalse(os.path.exists(s.kit + '/config/stand_ref.json'))
    def test_許していない番地(s):
        s.h.shutdown(); s.h.server_close(); s.h = SV.make(s.c, 0, dict(listen=s.ip, allow={'10.9.9.9'}, token=s.TOK), s.kit); s.u = f'http://{s.ip}:{s.h.server_port}'; threading.Thread(target=s.h.serve_forever, daemon=True).start(); time.sleep(.1)
        s.assertEqual(s.get('/v1/status')[0], 403)
    def test_記録を読む(s):
        c, b = s.get('/v1/records'); r = json.loads(b)['records']; s.assertEqual([(x['name'], x['files']) for x in r], [('20261213_094248', 2)])
        c, b = s.get('/v1/records/20261213_094248/files'); f = json.loads(b)['files']; s.assertEqual([x[0] for x in f], ['cam2/1.jpg', 'motor.csv'])
        c, b = s.get('/v1/records/20261213_094248/file?path=cam2/1.jpg'); s.assertEqual((c, b), (200, bytes(range(256)) * 40))
        c, b = s.get('/v1/records/_data/files'); s.assertEqual([x[0] for x in json.loads(b)['files']], ['stand_check_1.png'])
        for p in ('/v1/records/20261213_094248/file?path=../../config/common.toml', '/v1/records/20261213_094248/file?path=/etc/passwd', '/v1/records/_data/file?path=20261213_094248/motor.csv',
                  '/v1/records/..%2Fconfig/files', '/v1/records/x/files', '/v1/records/20261213_094248/file?path=', '/v1/records/20261213_094248/file?path=cam2'):
            s.assertEqual(s.get(p)[0], 404, p)
    def test_設定(s):
        for v in ('[remote]\nlisten = "0.0.0.0"\nallow = []\ntoken = "abcdefghijklmnop"\n', '[remote]\nallow = ["1.2.3.4"]\ntoken = "short"\n'):
            open(s.kit + '/config/local.toml', 'w').write(v); s.assertRaises(ValueError, SV.remote_cfg, s.kit)
        os.remove(s.kit + '/config/local.toml'); s.assertIsNone(SV.remote_cfg(s.kit))
class Stand(unittest.TestCase):
    """(2026-12-13)台座を合わせる案内。12-13 の cam2 の画像(このPCの写し)を使う"""
    C = os.path.join(ROOT, 'server/testdata/cam2')   # 画像は公開していない(無ければ飛ばす)
    def setUp(s):
        if not os.path.exists(s.C + '/1797126995007.jpg'): s.skipTest('12-13 の写しが無い')
        s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/'); os.symlink(ROOT + '/models', s.kit + '/models')
        s.c = SV.Controller(MockArm(), s.kit, record=False); s.c.dir = s.kit + '/data/r'; os.makedirs(s.c.dir + '/cam2')
        s.h = SV.make(s.c, 0); s.u = f'http://127.0.0.1:{s.h.server_port}'; threading.Thread(target=s.h.serve_forever, daemon=True).start(); time.sleep(.1)
    def tearDown(s): s.h.shutdown(); s.h.server_close(); s.c.close(); shutil.rmtree(s.kit)
    def put(s, name): shutil.copy(f'{s.C}/{name}', s.c.dir + '/cam2/')
    def req(s, p, post=False):
        r = urllib.request.Request(s.u + p, b'{}' if post else None, {'Content-Type': 'application/json'} if post else {})
        try:
            with urllib.request.urlopen(r, timeout=10) as x: return x.status, json.loads(x.read())
        except urllib.error.HTTPError as e: b = json.loads(e.read() or b'{}'); e.close(); return e.code, b
    def test_画像が無い(s): s.assertEqual(s.req('/v1/stand')[0], 409)
    def test_基準を取って比べる(s):
        s.put('1797126318998.jpg'); c, b = s.req('/v1/stand'); s.assertEqual((c, b['ref']), (200, False))
        os.remove(s.c.dir + '/cam2/1797126318998.jpg'); s.put('1797126995007.jpg')
        c, b = s.req('/v1/stand/ref', True); s.assertEqual((c, b['ref']), (200, True))
        t = time.time(); c, b = s.req('/v1/stand'); dt = time.time() - t
        s.assertTrue(b['ok'], b); s.assertLess(dt, 1.0)
        s.put('1797126318998.jpg')      # 名前が小さいので、一番新しいのは基準の画像のまま → 消して入れ替える
        os.remove(s.c.dir + '/cam2/1797126995007.jpg'); c, b = s.req('/v1/stand'); d = {x['rod']: x for x in b['discs']}
        s.assertFalse(b['ok']); s.assertFalse(b['cam']['moved']); s.assertTrue(d[0]['good'])
        s.assertGreater(d[60]['ey'], 15.0, d[60]); s.assertIn('奥', d[60]['move'])      # 15 時の直しで、上面だけを見るようにして 25.4 → 20.8 mm(見下ろす角の見積もりが変わった)
    @unittest.skip('カメラの画像は公開していない')
    def test_照り返しのある机(s):      # 計測用の PC の 12-13 15 時の 1 枚。机の照り返しと、コマの塔で上面が左右に割れた台座
        import stand_check as SC
        A = SC.read(ROOT + '/docs/分析/2026-12-13_台座の案内/計測PC_cam2_1500.jpg'); m = SC.white(A, SC.TOP)
        got = {k: SC.find(m, c, 130) for k, c in SC.GUESS.items()}
        for k, x in {-60: 278, 0: 443, 60: 839}.items(): s.assertIsNotNone(got[k], k); s.assertAlmostEqual(got[k][0], x, delta=5, msg=k)
class Lift(unittest.TestCase):
    """手先の高さを足す(local.toml の [place] z_lift_mm)"""
    Q = [0.0, -13.0, 31.0, -13.0, 92.0, 10.0]      # 運ぶ姿勢
    def mk(s, local):
        s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/')
        if local: open(s.kit + '/config/local.toml', 'w').write(local)
        s.arm = MockArm(start=s.Q); s.c = SV.Controller(s.arm, s.kit, record=False); time.sleep(.2)
    def tearDown(s): s.c.close(); shutil.rmtree(s.kit)
    def z(s, q):      # 手先の (水平の距離, 高さ, 向きの目安)。lift と別の計算(infer.fk)で確かめる
        import infer, math, numpy as np; T = infer.fk(np.radians(q[:5])); p = T[:3, 3]; return np.array([math.hypot(p[0] - infer.PAN_X, p[1]), p[2], float(T[2, :3] @ [1, 2, 3])])
    def test_足さない(s):
        s.mk(''); s.assertEqual(s.c.dz, 0); s.assertEqual(s.c.status()['z_lift_mm'], 0)
        for a, b in zip(s.c.present, s.arm.q): s.assertAlmostEqual(a, b, 6)
    def test_10mm(s):
        s.mk('[place]\nz_lift_mm = 10.0\n'); s.assertEqual(s.c.status()['z_lift_mm'], 10)
        p = s.c.present; d = s.z(s.arm.q) - s.z(p); s.assertAlmostEqual(d[1] * 1e3, 10, 2); s.assertLess(abs(d[0]) * 1e3, .05); s.assertLess(abs(d[2]), 1e-3)
        q0 = list(s.arm.q); s.c.post('/v1/torque', {'on': True}); time.sleep(.5)
        s.assertLess(max(abs(a - b) for a, b in zip(q0, s.arm.q)), .05)      # トルクを入れても跳ねない
        t = time.time()
        while time.time() - t < 1.5: s.c.post('/v1/target', {'deg': s.Q, 'source': 'm'}); time.sleep(.05)
        for a, b in zip(s.c.present, s.Q): s.assertAlmostEqual(a, b, delta=.3)    # 見かけの角度は指令どおり
        d = s.z(s.arm.q) - s.z(s.Q); s.assertAlmostEqual(d[1] * 1e3, 10, delta=.5); s.assertLess(abs(d[0]) * 1e3, .5)  # 実物は 10 mm 上
    def test_速さ(s):      # 制御の周期(20 ms)ごとに使うので、軽いこと(2026-12-12 に重くて周期が 46 ms に落ちた)
        import lift; q = [61, 0.6, 42.6, -38.2, 92.9, 10]; t = time.perf_counter()
        for _ in range(1000): lift.down(lift.up(q, .01), .01)
        s.assertLess(time.perf_counter() - t, .2); s.kit = tempfile.mkdtemp(); s.c = type('X', (), {'close': lambda *_: None})()
    def test_大を持つ間だけずらす(s):
        s.Q = [0.0, -20.0, 20.0, 0.0, 92.0, 10.0]; s.mk('[place]\nz_lift_mm = 10.0\nshift_mm = {ring_l = 16.5}\n'); s.c.post('/v1/torque', {'on': True}); time.sleep(.3)
        m = s.c.model; m.moves, m.k = [dict(piece='ring_s')], 0; m.phase, m.held = 'running', True; time.sleep(1.2); s.assertEqual(s.c.dr, 0)      # 小は 0
        m.moves = [dict(piece='ring_l')]; time.sleep(.5); s.assertGreater(s.c.dr, .004); s.assertLess(s.c.dr, .0125)      # 毎秒 20 mm
        time.sleep(1.0); s.assertAlmostEqual(s.c.dr, .0165, 6); s.assertEqual(s.c.safe.state, 'HOLD'); d = s.z(s.arm.q) - s.z(s.c.present); s.assertAlmostEqual(d[0] * 1e3, 16.5, delta=.6); s.assertAlmostEqual(d[1] * 1e3, 10, delta=.6)
        m.held = False; s.c.post('/v1/torque', {'on': False}); time.sleep(.2); s.assertEqual(s.c.dr, 0.0)     # (T16)脱力したら 0。低い所で変えないことは test_持ったらつかむ側のずらしを戻す で見る
        m.phase = 'idle'
    def test_始めの姿勢では足さない(s):
        import lift; q = [0.0, -98.5, 91.5, 34.4, 0.0, 95.0]; s.kit = tempfile.mkdtemp(); s.c = type('X', (), {'close': lambda *_: None})(); s.assertEqual(lift.up(q, .01), q)
    def test_変な値(s):
        for v in ('-1', '25'):
            s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/'); open(s.kit + '/config/local.toml', 'w').write(f'[place]\nz_lift_mm = {v}\n')
            s.assertRaises(ValueError, SV.Controller, MockArm(), s.kit, record=False); shutil.rmtree(s.kit)
        s.kit = tempfile.mkdtemp(); s.c = type('X', (), {'close': lambda *_: None})()
class Place(unittest.TestCase):
    """(2026-12-13 段階 2)置く間の新しい動き。A-2 つかめたか、B-1 止まり・遅く、B-2 当たったら上げる、A-4 手ごとのずらし"""
    HI = [0.0, -20.0, 20.0, 0.0, 92.0, 10.0]      # 手先 0.237 m(Z_CLEAR 0.182 より上)、行き先 0° の棒の向き
    LO = [0.0, 0.6, 42.6, -38.2, 92.9, 10.0]      # 手先 0.135 m(下)
    GR = '[place]\ngrip_range_deg = {ring_s = [0.5, 6.5], ring_m = [7.0, 14.5], ring_l = [17.5, 22.0]}\n'
    def mk(s, local, start, safety=''):
        s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); t = open(ROOT + '/config/common.toml', encoding='utf-8').read()
        if safety: k_, v_ = safety.split('='); t = t.replace(k_.strip() + ' = 0.0', f'{k_.strip()} = {v_.strip()}')
        open(s.kit + '/config/common.toml', 'w', encoding='utf-8').write(t)
        if local: open(s.kit + '/config/local.toml', 'w', encoding='utf-8').write(local)
        s.arm = MockArm(start=start); s.c = SV.Controller(s.arm, s.kit, record=False); time.sleep(.2); s.c.post('/v1/torque', {'on': True}); time.sleep(.1)
    def tearDown(s): s.c.close(); shutil.rmtree(s.kit)
    def run_(s, piece='ring_m', dst=0, k=0, mode='one', held=True):      # 推論の代わりに、手の途中の形を作る
        m = s.c.model; m.moves = [dict(piece=piece, src=60, dst=dst, src_level=0, dst_level=0)] * 7; m.k, m.mode, m.t0, m.phase, m.held = k, mode, time.time(), 'running', held
    def drive(s, q, sec):      # sec 秒、指令を送り続ける
        t = time.time()
        while time.time() - t < sec:
            try: s.c.post('/v1/target', {'deg': q, 'source': 'model'})
            except ValueError: return
            time.sleep(.02)
    def test_つかむ手だけ上げる(s):      # (2026-12-13)pick_lift_mm
        s.mk('[place]\npick_lift_mm = {"0" = 4.0}\n', s.HI); m = s.c.model
        def go(level, held, src=0):
            m.moves = [dict(piece='ring_s', src=src, dst=60, src_level=level, dst_level=0)] * 7; m.k, m.mode, m.t0, m.phase, m.held = 0, 'seven_auto', time.time(), 'running', held; s.drive(s.HI, 0.6); return s.c.dpz * 1000
        s.assertAlmostEqual(go(0, False), 4.0, delta=0.05)
        u = s.c.up(s.HI); s.assertAlmostEqual((lift.hand_z(u) - lift.hand_z(s.HI)) * 1000, 4.0 + s.c.dz_mm, delta=0.5)      # 送る角度で手が上がる
        s.assertAlmostEqual(go(0, True), 4.0, delta=0.05)       # 持っている間は保つ(棒の向きから離れても)
        m.held = False; s.drive(s.HI, 0.6); s.assertAlmostEqual(s.c.dpz * 1000, 0.0, delta=0.05)      # 放したら 0
        m.held = True; s.drive(s.HI, 0.3); s.assertAlmostEqual(s.c.dpz * 1000, 0.0, delta=0.05)      # 同じ手では、もう上げない
        s.assertAlmostEqual(go(1, False), 0.0, delta=0.05)      # 段 1 は設定なし
        s.assertAlmostEqual(go(0, False, src=60), 0.0, delta=0.05)      # 元の棒の向きでない(土台 0° と棒 60°)
        s.assertEqual(s.c.cfg['place']['pick_lift_mm'], {'0': 4.0})
        m.phase = 'idle'; s.drive(s.HI, 0.1); s.assertEqual(s.c.dpz, 0.0)      # 走っていなければ、すぐ 0
    def test_コマごとの上げる量(s):
        s.mk('[place]\npick_lift_mm = {"0" = 4.0}\npick_lift_piece_mm = {ring_l = 0.0, ring_m = 2.0}\n', s.HI); m = s.c.model
        for piece, want in (('ring_l', 0.0), ('ring_m', 2.0), ('ring_s', 4.0)):
            m.moves = [dict(piece=piece, src=0, dst=60, src_level=0, dst_level=0)] * 7; m.k, m.mode, m.t0, m.phase, m.held = 0, 'seven_auto', time.time(), 'running', False
            s.drive(s.HI, 0.6); s.assertAlmostEqual(s.c.dpz * 1000, want, delta=0.05, msg=piece)
        s.assertEqual(s.c.cfg['place']['pick_lift_piece_mm'], {'ring_l': 0.0, 'ring_m': 2.0})
    def test_つかむ高さの設定がおかしい(s):
        s.mk('', s.HI)      # tearDown のため
        for bad in ('{"3" = 1.0}', '{"0" = 11.0}', '{"0" = -1.0}', 'BAD'):
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write('[place]\npick_lift_piece_mm = {ring_x = 1.0}\n' if bad == 'BAD' else f'[place]\npick_lift_mm = {bad}\n')
            with s.assertRaises(ValueError): SV.Controller(MockArm(), kit, record=False)
            shutil.rmtree(kit)
    def test_設定しなければ今までと同じ(s):
        s.mk('', s.HI); s.run_(); s.arm.q[5] = s.arm.goal[5] = -8.6; s.drive(s.HI[:5] + [-8.6], .5); s.assertEqual(s.c.safe.state, 'MOVING'); s.assertEqual(s.c.status()['place'], dict(on=False, pause=''))
        s.c.model.phase = 'idle'
    def test_つかめていなければ止まる(s):
        for g, stop in ((-8.6, True), (6.7, True), (10.0, False)):      # 空の手、斜めに持った中(12-13 の 4 回目 6 手目)、ふつうの中
            s.mk(s.GR, s.HI[:5] + [g]); s.run_(); s.drive(s.HI[:5] + [g], .5); st = s.c.status()
            s.assertEqual(st['state'] == 'STOPPED', stop, (g, st['reason'])); stop and s.assertIn('つかめていない', st['reason'])
            s.c.model.phase = 'idle'; s.tearDown()
        s.mk('', s.HI)
    def test_確かめは持ち上げたとき1回だけ(s):
        s.mk(s.GR, s.HI[:5] + [10.0]); s.run_(); s.drive(s.HI[:5] + [10.0], .3); s.arm.q[5] = -8.6; s.drive(s.HI[:5] + [-8.6], .5); s.assertEqual(s.c.safe.state, 'MOVING')      # 確かめたあとは見ない(放す・開くで止まらない)
        s.c.model.phase = 'idle'
    def test_当たったら止まって上げる(s):
        for kind in ('load', 'follow'):
            s.mk('', s.LO, '' if kind == 'follow' else 'place_load_pct = 20.0'); s.run_(); s.c.pl = dict(key=(s.c.model.t0, 0), checked=True, entered=True, hold_end=0.0, place=False)
            if kind == 'follow': s.c.safe.cfg.place_follow_deg = 1.0
            z0 = lift_z(s.arm.q); s.drive(s.LO, .3); s.assertEqual(s.c.safe.state, 'MOVING'); s.assertTrue(s.c.status()['place']['on'])      # 置く間に入った。ふつうは止まらない
            if kind == 'load': tel = s.arm.telemetry; s.arm.telemetry = lambda: {**tel(), 'load': [0, -30.0, 0, 0, 0, 0]}
            else: s.arm.stuck = True; q = list(s.LO); q[1] -= 3; s.drive(q, .3)
            s.drive(s.LO, .2); st = s.c.status(); s.assertEqual(st['state'], 'STOPPED'); s.assertIn('置く間の当たり', st['reason'])
            s.arm.stuck = False; time.sleep(2.5); s.assertIsNone(s.c.safe.backoff); s.assertAlmostEqual((lift_z(s.arm.q) - z0) * 1000, 20, delta=1.5)      # 20 mm 上がって止まる
            s.c.model.phase = 'idle'; s.tearDown()
        s.mk('', s.HI)
    def test_停止ボタンで上げるのをやめる(s):
        s.mk('', s.LO, 'place_load_pct = 20.0'); s.run_(); s.c.pl = dict(key=(s.c.model.t0, 0), checked=True, entered=True, hold_end=0.0, place=False)
        tel = s.arm.telemetry; s.arm.telemetry = lambda: {**tel(), 'load': [0, -30.0, 0, 0, 0, 0]}; s.drive(s.LO, .3); s.assertIsNotNone(s.c.safe.backoff)
        time.sleep(.2); s.c.post('/v1/stop', {}); c = list(s.c.safe.cmd); time.sleep(.5); s.assertIsNone(s.c.safe.backoff); s.assertEqual(s.c.safe.cmd, c)
        s.c.model.phase = 'idle'
    def test_置く間は遅く_時計を止める(s):
        s.mk('[place]\nhold_above_rod_s = 0.4\ndescend_rate = 10.0\n', s.LO); s.c.safe.slow = False; s.run_(); s.c.pl = dict(key=(s.c.model.t0, 0), checked=True, entered=False, hold_end=0.0, place=False)
        s.drive(s.LO, .1); s.assertEqual(s.c.place_pause(time.perf_counter()), 'hold'); s.drive(s.LO, .4)
        q = list(s.LO); q[2] += 8; c = []; t = time.time()
        while time.time() - t < .5: s.c.post('/v1/target', {'deg': q, 'source': 'model'}); c.append((time.perf_counter(), s.c.safe.cmd[2], s.c.place_pause(time.perf_counter()))); time.sleep(.02)
        v = (c[-1][1] - c[0][1]) / (c[-1][0] - c[0][0]); s.assertLess(v, 10.5); s.assertGreater(v, 8); s.assertEqual(c[5][2], 'lag')      # 10°/秒、遅れている間は時計を止める
        s.drive(q, 1.0); s.assertEqual(s.c.place_pause(time.perf_counter()), '')      # 追いついたら動かす
        s.c.model.phase = 'idle'
    def test_手ごとのずらし(s):
        s.mk('[place]\nshift_move_mm = {"7" = [0.0, 10.0]}\n', s.HI); s.run_(mode='seven_auto', k=5); s.drive(s.HI, 1.0); s.assertEqual(s.c.dt, 0)      # 6 手目は 0
        s.c.model.k = 6; s.drive(s.HI, 1.0); s.assertAlmostEqual(s.c.dt, .010, 6)
        s.assertAlmostEqual(lat_mm(s.arm.q, s.c.present), 10.0, delta=.2)      # (T16、E4・E6)横 +10 は、棒の所(回る軸から 0.28 m)で腕から見て右へ 10 mm(R_PAN を使わずに順運動学で)
        for a, b in zip(s.c.present, s.HI): s.assertAlmostEqual(a, b, delta=.3)      # 見かけの角度は指令どおり
        s.c.model.phase = 'idle'
    def test_つかむ前のずらし(s):      # (T16)pick_shift_move_mm。7 手続けての手ごと、手の始めから(元の棒の窓は見ない: 土台 0°、元の棒 60°)
        s.mk('[place]\npick_shift_move_mm = {"4" = [0.0, -7.0]}\n', s.HI); s.run_(mode='seven_auto', k=2, held=False); s.drive(s.HI, .6); s.assertEqual(s.c.dt, 0)      # 3 手目は 0
        s.c.model.k = 3; s.drive(s.HI, .6); s.assertAlmostEqual(s.c.dt, -.007, 6); s.assertEqual(s.c.dr, 0)
        s.assertAlmostEqual(lat_mm(s.arm.q, s.c.present), -7.0, delta=.2)      # 腕から見て左へ 7 mm
        s.assertEqual(s.c.cfg['place']['pick_shift_move_mm'], {'4': [0.0, -7.0]})
        s.c.model.phase = 'idle'
    def test_持ったらつかむ側のずらしを戻す(s):      # 持ったら、Z_CLEAR より上で、持つ側の値(shift_move_mm)へ毎秒 20 mm で
        s.mk('[place]\npick_shift_move_mm = {"4" = [-4.0, -3.0]}\nshift_move_mm = {"4" = [2.0, 1.0]}\n', s.HI); s.run_(mode='seven_auto', k=3, held=False); s.drive(s.HI, .5)
        s.assertAlmostEqual(s.c.dr, -.004, 6); s.assertAlmostEqual(s.c.dt, -.003, 6)
        s.c.model.held = True; s.drive(s.HI, .1); s.assertGreater(s.c.dt, -.003); s.assertLess(s.c.dt, .001)      # 戻る途中(4 mm を 0.2 秒)
        s.drive(s.HI, .5); s.assertAlmostEqual(s.c.dr, .002, 6); s.assertAlmostEqual(s.c.dt, .001, 6)
        s.c.model.phase = 'idle'; s.tearDown()
        s.mk('[place]\npick_shift_move_mm = {"4" = [-4.0, -3.0]}\n', s.LO); s.run_(mode='seven_auto', k=3, held=False); s.drive(s.LO, .5)
        s.assertEqual((s.c.dr, s.c.dt), (0.0, 0.0))      # Z_CLEAR より下では変えない
        s.c.model.phase = 'idle'
    def test_つかむ前のずらしはoneでは効かない(s):
        s.mk('[place]\npick_shift_move_mm = {"1" = [-4.0, -3.0]}\n', s.HI); s.run_(mode='one', k=0, held=False); s.drive(s.HI, .5); s.assertEqual((s.c.dr, s.c.dt), (0.0, 0.0))
        s.c.model.phase = 'idle'
    def test_止まったらずらしを保つ(s):      # (T16、E0・E7)止まったら dr・dt・dpz を保ち(送る角度を変えない)、脱力で 0
        s.mk('[place]\npick_shift_move_mm = {"4" = [-4.0, -7.0]}\npick_lift_mm = {"0" = 4.0}\n', s.HI); s.run_(mode='seven_auto', k=3, held=False)
        s.c.model.moves = [dict(piece='ring_s', src=0, dst=60, src_level=0, dst_level=0)] * 7; s.drive(s.HI, .6)
        v = (s.c.dr, s.c.dt, s.c.dpz); s.assertAlmostEqual(v[1], -.007, 6); s.assertAlmostEqual(v[2], .004, 6); g = list(s.arm.goal)
        s.c.post('/v1/stop', {}); s.c.model.phase = 'wait'; time.sleep(.5)      # 方策のスレッドが抜けた後と同じ形
        s.assertEqual((s.c.dr, s.c.dt, s.c.dpz), v); s.assertLess(max(abs(a - b) for a, b in zip(s.arm.goal, g)), .05)
        s.c.post('/v1/torque', {'on': False}); time.sleep(.2); s.assertEqual((s.c.dr, s.c.dt, s.c.dpz), (0.0, 0.0, 0.0))
    def test_当たりの線はlocalで上書き(s):
        s.mk('[safety]\nplace_load_pct = 20.0\nfollow_err = 99.0\n[place]\n', s.HI); c = s.c.safe.cfg; s.assertEqual((c.place_load_pct, c.follow_err), (20.0, 20.0)); s.assertEqual(s.c.cfg['safety']['place_load_pct'], 20.0)      # ほかの安全の値は上書きしない
    def test_変な設定(s):
        s.mk('', s.HI)
        for v in ('grip_range_deg = {ring_s = [5, 1]}', 'grip_range_deg = {ring_x = [1, 5]}', 'hold_above_rod_s = 5', 'descend_rate = 1', 'shift_move_mm = {"8" = [0, 0]}', 'shift_move_mm = {"1" = [40, 0]}', 'pick_shift_move_mm = {"8" = [0, 0]}', 'pick_shift_move_mm = {"4" = [0, -16]}', 'pick_shift_move_mm = {"4" = [11, 0]}'):
            k = tempfile.mkdtemp(); os.mkdir(k + '/config'); shutil.copy(ROOT + '/config/common.toml', k + '/config/'); open(k + '/config/local.toml', 'w').write(f'[place]\n{v}\n')
            s.assertRaises(ValueError, SV.Controller, MockArm(), k, record=False); shutil.rmtree(k)
class FakeInf:
    """推論の代わり(class E0)。テストが決めた見かけの角度と held を返す"""
    def __init__(s, q): s.q, s.held = list(q), False
    def ask(s, timeout, cmd, **d): return {} if cmd == 'start' else dict(action=[math.radians(x) for x in s.q], t=0.0, held=s.held, end=False, timeout=False)
    def close(s): pass
class E0(unittest.TestCase):
    """(T16)E0: 止まった瞬間に、つかむ手を上げた量 dpz が 1 周期で 0 になり、送る指令の手先が 4 mm 下がった(docs/分析/2026-12-14_E0_止まったときの上げた量)。
    本物の Runner._run を偽の推論で回し、周期ごとに送った角度の手先の高さを見る。7 手目(段 0 の小、−60° → +60°)、pick_lift_mm = {"0" = 4.0}"""
    HI = [60.0, -20.0, 20.0, 0.0, 92.0, 3.0]; HI_DST = [-60.0, -20.0, 20.0, 0.0, 92.0, 3.0]; LO_DST = [-60.0, 0.6, 42.6, -38.2, 92.9, 3.0]
    def setUp(s):
        s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/')
        open(s.kit + '/config/local.toml', 'w', encoding='utf-8').write('[place]\npick_lift_mm = {"0" = 4.0}\n')
        s.arm = MockArm(start=s.HI); s.c = SV.Controller(s.arm, s.kit, record=False); s.z = []; orig = s.c.tick
        def tick():
            orig()
            with s.c.lock: s.z.append((s.c.safe.state, lift.hand_z(s.arm.goal) * 1000))
        s.c.tick = tick; time.sleep(.2); s.c.post('/v1/torque', {'on': True}); time.sleep(.2); s.c.safe.slow = False
        m = s.c.model; s.f = FakeInf(s.HI); m.inf, m.name, m.mode, m.moves, m.k, m.phase = s.f, 'fake', 'seven_auto', moves7(-60, 60), 6, 'ready'
        m.start(); time.sleep(.6); s.assertAlmostEqual(s.c.dpz, .004, 6); s.f.held = True; time.sleep(.3)
    def tearDown(s): s.c.close(); shutil.rmtree(s.kit)
    def stop_and_check(s):
        n = len(s.z); s.c.post('/v1/stop', {}); time.sleep(.6)
        with s.c.lock: z = s.z[n - 1:]
        worst = min(b[1] - a[1] for a, b in zip(z, z[1:])); s.assertEqual(s.c.model.phase, 'wait'); s.assertEqual(s.c.safe.state, 'STOPPED')
        s.assertGreater(worst, -.05, f'止まったあと、送る指令の手先が 1 周期で {worst:.2f} mm 下がった'); s.assertAlmostEqual(s.c.dpz, .004, 6)
    def test_運ぶ前に停止(s): s.stop_and_check()
    def test_置く間に停止(s):
        s.f.q = list(s.HI_DST); time.sleep(2.0); s.f.q = list(s.LO_DST); time.sleep(1.2); s.assertTrue(s.c.pl.get('place'), '置く間に入っていない'); s.stop_and_check()
class Kaku24(unittest.TestCase):
    """(2026-12-14 T24)較正: 姿勢へ移動(/v1/pose)・土台の細かい合わせ(jog)・土台の零点 pan_zero_deg"""
    CSV = ROOT + '/server/testdata/poses.csv'
    def mk(s, local='', arm=None):
        s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/'); os.symlink(ROOT + '/models', s.kit + '/models')
        if local: open(s.kit + '/config/local.toml', 'w').write(local)
        s.arm = arm or MockArm(); s.c = SV.Controller(s.arm, s.kit, record=False); s.h = SV.make(s.c, 0); s.u = f'http://127.0.0.1:{s.h.server_port}'; threading.Thread(target=s.h.serve_forever, daemon=True).start(); time.sleep(.15)
    def tearDown(s):
        if hasattr(s, 'h'): s.h.shutdown(); s.h.server_close(); s.c.close()
        shutil.rmtree(getattr(s, 'kit', '/nonexistent'), ignore_errors=True)
    def post(s, p, d):
        r = urllib.request.Request(s.u + p, json.dumps(d).encode(), {'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(r, timeout=3) as x: return x.status
        except urllib.error.HTTPError as e: e.close(); return e.code
    def st(s):
        with urllib.request.urlopen(s.u + '/v1/status', timeout=3) as r: return json.load(r)
    def poses(s):      # 確かめ1_零点.csv の「本番」の 8 行(台座・土台・肩・ひじ・手首曲げ・手首回り・握り)
        return {r[1]: [float(x) for x in r[3:9]] for r in csv.reader(open(s.CSV, encoding='utf-8-sig')) if r[0] == '本番'}
    # ---- 設定 ----
    def test_姿勢の表はCSVの本番8行(s):
        s.mk(); P = s.poses(); s.assertEqual(len(P), 8); got = {p['name']: p['deg'] for p in s.st()['calib']['poses']}
        s.assertEqual(got, P)      # 基準: CSV の「本番」の行。列は 土台・肩・ひじ・手首曲げ・手首回り・握り
    def test_既定は0で今までと同じ(s):
        s.mk(); s.assertEqual(s.c.pan_zero, 0.0); q = [10.0, 20.0, 30.0, -40.0, 50.0, 60.0]; s.assertEqual(s.c.up(q), q); s.assertEqual(s.c.down(q), q)
        s.assertEqual(s.st()['calib']['pan_zero_deg'], 0.0)
    def test_上限(s):
        for v in ('5.0', '-5.0', '0'):
            s.mk(f'[calib]\npan_zero_deg = {v}\n'); s.assertEqual(s.c.pan_zero, float(v)); s.tearDown(); del s.h
        for v in ('5.1', '-5.5', '"1"', 'true', 'nan', 'inf'):
            s.assertRaises(ValueError, SV.Controller, MockArm(), s.kit_with(f'[calib]\npan_zero_deg = {v}\n'), record=False); shutil.rmtree(s.kit)
    def kit_with(s, local):
        s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/'); open(s.kit + '/config/local.toml', 'w').write(local); return s.kit
    def test_meta_jsonに出る(s):
        s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/'); open(s.kit + '/config/local.toml', 'w').write('[calib]\npan_zero_deg = -1.25\n')
        c = SV.Controller(MockArm(), s.kit); time.sleep(.1); m = json.load(open(c.dir + '/meta.json', encoding='utf-8')); c.close()
        s.assertEqual(m['config']['calib']['pan_zero_deg'], -1.25); s.assertEqual(len(m['config']['calib']['poses']), 8)
    # ---- pan_zero_deg の変換 ----
    def test_往復で元に戻る(s):
        s.mk('[calib]\npan_zero_deg = 2.5\n[place]\nz_lift_mm = 10.0\nshift_mm = {ring_l = 16.5}\n'); s.c.dr, s.c.dt, s.c.dpz = .0165, .004, .004
        for q in ([0.0, -13.0, 31.0, -13.0, 92.0, 10.0], [-60.3, 26.2, 40.9, -62.3, 93.2, 30.0], [61, 0.6, 42.6, -38.2, 92.9, 10]):
            u = s.c.up(q); d = s.c.down(u)
            for a, b in zip(d, q): s.assertAlmostEqual(a, b, delta=2e-5)      # lift.down の収束の許し(1e-6 の繰り返し)
    def test_実際の土台の角度は見かけ足す零点(s):
        s.mk('[calib]\npan_zero_deg = 2.5\n'); q = [10.0, 20.0, 30.0, -40.0, 50.0, 60.0]; u = s.c.up(q)
        s.assertAlmostEqual(u[0], 12.5, 9); s.assertEqual(u[1:], q[1:]); s.assertAlmostEqual(s.c.down(u)[0], 10.0, 9)
        s.arm.q = [12.5, 0, 0, 0, 0, 0]; time.sleep(.1); s.assertAlmostEqual(s.c.present[0], 10.0, 1)      # 腕が 12.5° を読んだら、見かけは 10°
        # dt(横のずらし)と同じ所に入る: dt を足しても、零点の分は同じだけ足される
        s.c.dt = .004; s.assertAlmostEqual(s.c.up(q)[0], 10 + 2.5 + math.degrees(.004 / SV.R_PAN), 9)
    def test_トルクを入れても跳ねない(s):
        s.mk('[calib]\npan_zero_deg = 3.0\n', MockArm(start=[3.0, -98.5, 94.5, 34.4, 0.0, 95.0])); time.sleep(.2); s.assertAlmostEqual(s.c.present[0], 0.0, 1)
        q0 = list(s.arm.q); s.post('/v1/torque', {'on': True}); time.sleep(.5); s.assertLess(max(abs(a - b) for a, b in zip(q0, s.arm.q)), .05)
    def test_補正の符号(s):
        """差 = 実物 − モデル(右 +)。案 = −差 ÷ (R_PAN×π/180×1000)。実物の手の横位置 = 腕の土台の角度 × mm/度 + 隠れたずれ。案を零点に入れると、実物とモデルの差が 0 に近づく"""
        s.mk(); k = SV.R_PAN * math.pi / 180 * 1000; s.assertAlmostEqual(k, 4.89, 2)
        for hidden in (+2.0, -3.0):      # 実物が、モデルより hidden mm 右(+)/左(−)にいる
            app = 10.0      # 見かけの土台の角度。モデルの手の横位置 = app × k
            real = lambda pz: (s.c.up([app, 0, 0, 0, 0, 0]) if pz is None else [app + pz] + [0] * 5)[0] * k + hidden      # pz 度の零点を入れたときの、実物の手の横位置
            diff = real(0.0) - app * k; s.assertAlmostEqual(diff, hidden, 9)
            pz = SV.pan_zero_proposal(diff); s.assertAlmostEqual(pz, -hidden / k, 9)
            s.assertLess(abs(real(pz) - app * k), 1e-9); s.assertLess(abs(real(pz) - app * k), abs(diff))      # 補正後に近づく
            s.assertEqual(pz > 0, hidden < 0)      # 実物が右(+)なら、零点は負(左へ戻す)
        s.assertEqual(SV.pan_zero_proposal(0.0), 0.0)
    def test_補正の符号_変換を通す(s):
        """上の式でなく、サーバーの up() を通して、送る角度が案の分だけ増減することを見る"""
        s.mk(); diff = 6.0; pz = SV.pan_zero_proposal(diff); s.assertLess(pz, 0)      # 実物が右 6 mm → 零点は −1.23°
        s.assertAlmostEqual(pz, -6.0 / 4.887, 3); s.c.pan_zero = pz; s.assertAlmostEqual(s.c.up([10.0, 0, 0, 0, 0, 0])[0], 10 + pz, 9)
    # ---- 保存 ----
    def test_保存とバックアップ(s):
        s.mk('[place]\nz_lift_mm = 5.0   # 板\n'); lf = s.kit + '/config/local.toml'; before = open(lf, encoding='utf-8').read()
        s.assertEqual(s.post('/v1/calib/pan_zero', {'deg': -1.23}), 200); t = open(lf, encoding='utf-8').read()
        s.assertIn('z_lift_mm = 5.0   # 板', t); s.assertEqual(SV.toml(lf)['calib']['pan_zero_deg'], -1.23); s.assertEqual(SV.toml(lf)['place']['z_lift_mm'], 5.0)
        bak = [f for f in os.listdir(s.kit + '/config') if f.startswith('local.toml.bak_')]; s.assertEqual(len(bak), 1); s.assertEqual(open(s.kit + '/config/' + bak[0], encoding='utf-8').read(), before)
        j = s.st()['calib']; s.assertEqual((j['pan_zero_deg'], j['pan_zero_saved'], j['pending']), (0.0, -1.23, True)); s.assertEqual(s.c.pan_zero, 0.0)      # 反映は起動し直したとき
        s.assertEqual(s.post('/v1/calib/pan_zero', {'deg': 0.0}), 200); s.assertEqual(SV.toml(lf)['calib']['pan_zero_deg'], 0.0); s.assertEqual(s.st()['calib']['pending'], False)      # 0 に戻す
        s.assertEqual(len(s.st()['calib']['poses']), 8)
    def test_保存_local無しなら作る(s):
        s.mk(); s.assertFalse(os.path.exists(s.kit + '/config/local.toml')); s.assertEqual(s.post('/v1/calib/pan_zero', {'deg': 1.0}), 200); s.assertEqual(SV.toml(s.kit + '/config/local.toml')['calib']['pan_zero_deg'], 1.0)
    def test_保存を断る(s):
        s.mk('[calib]\npan_zero_deg = 1.0\n'); lf = s.kit + '/config/local.toml'; t0 = open(lf).read()
        for d in ({'deg': 5.1}, {'deg': -6}, {'deg': 'a'}, {'deg': True}, {'deg': float('nan')}, {}): s.assertEqual(s.post('/v1/calib/pan_zero', d), 409, d)
        s.post('/v1/torque', {'on': True}); s.post('/v1/target', {'deg': [20] + Z[1:], 'source': 'g'}); s.assertEqual(s.post('/v1/calib/pan_zero', {'deg': 0.5}), 409)      # 動いている間は書かない
        s.post('/v1/stop', {}); s.post('/v1/release', {'source': 'g'}); s.assertEqual(open(lf).read(), t0); s.assertEqual([f for f in os.listdir(s.kit + '/config') if '.bak_' in f], [])      # 断ったときは、書かない・写しも取らない
        s.assertEqual(s.post('/v1/calib/pan_zero', {'deg': 0.5}), 200)      # 止まっている(STOPPED)なら書ける
    def test_保存はモデル実行中は断る(s):
        s.mk(); s.c.model.phase = 'running'; s.assertEqual(s.post('/v1/calib/pan_zero', {'deg': 0.5}), 409); s.c.model.phase = 'idle'
    # ---- 土台の細かい合わせ ----
    def test_細かい合わせ(s):
        s.mk(); s.post('/v1/torque', {'on': True}); time.sleep(.1)
        for j in (0, 1, 3):
            for d in (0.1, -0.1, 0.5, -0.5):
                c0 = s.st()['joints'][j]['cmd']; s.assertEqual(s.post('/v1/jog', {'joint': j, 'deg': d, 'source': 'gui'}), 200); time.sleep(.15); s.assertEqual(s.post('/v1/release', {'source': 'gui'}), 200)
                time.sleep(.05); v = s.st(); s.assertAlmostEqual(v['joints'][j]['cmd'] - c0, d, 2); s.assertEqual(v['state'], 'HOLD')      # 1 回で、その量だけ動いて止まる
        time.sleep(.5); s.assertEqual(s.st()['state'], 'HOLD')      # 途切れで止まらない
    # ---- 姿勢へ移動 ----
    def start(s, name, **kw):
        s.mk(**kw); s.post('/v1/torque', {'on': True}); s.log = []; w0 = s.arm.write
        def w(deg): s.log.append((time.perf_counter(), list(deg))); w0(deg)
        s.arm.write = w
    def test_経路は3段で上げてから回して下ろす(s):
        import pose; P = s.poses(); q0, q1 = P['零(土台 0°)'], P['1 手目で放す']; m = pose.Move(q0, q1)
        s.assertEqual([x[0] for x in m.segs], ['上げる', '回す', '下ろす'])
        zs = {n: [lift_z(m.at(i * .02)[1]) for i in range(int(m.total / .02)) if m.at(i * .02)[0] == n] for n in ('上げる', '回す', '下ろす')}
        a, b, c = (m.segs[i] for i in range(3)); s.assertEqual(a[1][0], a[2][0]); s.assertEqual(c[1][0], c[2][0]); s.assertEqual(b[2][0], q1[0])      # 上げる・下ろすでは土台は動かさない
        s.assertGreater(zs['上げる'][-1], zs['上げる'][0]); s.assertGreaterEqual(min(zs['回す']), pose.Z_SAFE - 1e-6); s.assertLess(zs['下ろす'][-1], zs['下ろす'][0])
        s.assertAlmostEqual(lift_z(m.at(0)[1]), lift_z(q0), 9); s.assertEqual(m.at(m.total + 1)[1], q1)
    def test_経路の速さは20以下(s):
        import pose; P = list(s.poses().values()) + [[0.0, -98.5, 91.5, 34.4, 0.0, 95.0]]
        for q0 in P:
            for q1 in P:
                if q0 is q1: continue
                m = pose.Move(q0, q1); n = int(m.total / .02) + 2; v = max(max(abs(x - y) for x, y in zip(m.at(i * .02)[1], m.at((i + 1) * .02)[1])) / .02 for i in range(n))
                s.assertLessEqual(v, 20 + 1e-6, (q0, q1)); s.assertGreater(v, 19.0) if m.total > 1 else None
    def test_移動して着いたら保持(s):
        s.start('x'); P = s.poses(); q1 = P['2 手目で放す']; s.assertEqual(s.post('/v1/pose', {'name': '2 手目で放す'}), 200); seen = []; t = time.time()
        while time.time() - t < 25:
            j = s.st(); p = j['pose']
            if not seen or seen[-1] != p['stage']: seen.append(p['stage'])
            if p['phase'] != 'moving': break
            time.sleep(.05)
        j = s.st(); s.assertEqual(j['pose']['phase'], 'arrived', j['pose']); s.assertEqual([x for x in seen if x], ['上げる', '回す', '下ろす', '着くのを待つ'])
        s.assertEqual(j['state'], 'HOLD'); s.assertIsNone(j['owner']); s.assertEqual(j['reason'], '')
        for a, b in zip([x['present'] for x in j['joints']], q1): s.assertAlmostEqual(a, b, delta=1.0)
        time.sleep(.8); s.assertEqual(s.st()['state'], 'HOLD'); s.assertEqual(s.st()['pose']['phase'], 'arrived')      # 着いたあとも止まらない(保持)
        L = s.log
        sp = [max(abs(x - y) for x, y in zip(a[1], b[1])) / (b[0] - a[0]) for a, b in zip(L, L[1:]) if .005 < b[0] - a[0] < .2]; s.assertLess(sorted(sp)[int(len(sp) * .99)], 21)      # 腕へ書いた値の速さ(99 %点)。時計のゆらぎを見て 21
        zz = [lift_z(x[1]) for x in L]; s.assertGreater(max(zz), pose_z_safe() - 1e-3)      # 実際に上げた
    def test_名前でも角度でも(s):
        s.start('x'); P = s.poses(); s.assertEqual(s.post('/v1/pose', {'deg': P['零(土台 0°)']}), 200); s.assertTrue(s.wait_pose('arrived', 25)); s.assertAlmostEqual(s.st()['joints'][0]['present'], 0.0, delta=.7)
    def wait_pose(s, ph, sec):
        t = time.time()
        while time.time() - t < sec:
            if s.st()['pose']['phase'] == ph: return True
            time.sleep(.05)
        return False
    def test_停止で止まる(s):
        s.start('x'); s.post('/v1/pose', {'name': '1 手目で放す'}); time.sleep(1.0); s.assertEqual(s.st()['pose']['phase'], 'moving'); a = s.arm.q[1]
        t = time.perf_counter(); s.post('/v1/stop', {}); j = s.st(); s.assertEqual(j['state'], 'STOPPED'); s.assertEqual(j['pose']['phase'], 'stopped'); s.assertLess(time.perf_counter() - t, .3)
        time.sleep(1.0); q = list(s.arm.q); time.sleep(.6); s.assertLess(max(abs(a - b) for a, b in zip(s.arm.q, q)), .01)      # 止まったあと動かない(遅れの余りは 1 秒で消える)
        s.assertEqual(s.post('/v1/pose', {'name': '1 手目で放す'}), 409)      # 停止中は受け付けない
        s.post('/v1/clear', {}); s.assertEqual(s.st()['pose']['phase'], 'stopped'); time.sleep(.5); s.assertLess(max(abs(a - b) for a, b in zip(s.arm.q, q)), .01)      # 解いても、続きを勝手に動かさない
    def test_指令が途切れたら止まる(s):      # 毎周期出すのはサーバーの責任。出す側が止まれば、safety の watchdog(0.3 秒)が効く
        s.start('x'); s.post('/v1/pose', {'name': '1 手目で放す'}); time.sleep(.6); age = []
        for _ in range(20): age.append(time.perf_counter() - s.c.safe.t_cmd); time.sleep(.03)
        s.assertLess(max(age), .1); s.assertEqual(s.c.safe.state, 'MOVING')      # 出している間は、指令が新しい
        s.c._pose_step = lambda now: None; t = time.time()      # 出す側が止まったことにする
        while time.time() - t < 2 and s.c.safe.state != 'STOPPED': time.sleep(.02)
        s.assertEqual((s.c.safe.state, s.c.safe.reason), ('STOPPED', '指令が途切れた')); s.assertLess(time.time() - t, .6)
    def test_断る(s):
        s.mk(); s.assertEqual(s.post('/v1/pose', {'name': '1 手目で放す'}), 409)      # トルク前
        s.post('/v1/torque', {'on': True}); P = s.poses()
        for d in ({}, {'name': '無い'}, {'deg': [0] * 5}, {'deg': [0, 0, 0, 0, 0, 999]}, {'deg': [float('nan')] + [0] * 5}, {'deg': ['a'] * 6}, {'name': '零(土台 0°)', 'deg': [0] * 6}, {'deg': [True] * 6}): s.assertEqual(s.post('/v1/pose', d), 409, d)
        s.c.model.phase = 'running'; s.assertEqual(s.post('/v1/pose', {'name': '零(土台 0°)'}), 409); s.c.model.phase = 'idle'
        s.assertEqual(s.post('/v1/pose', {'name': '零(土台 0°)'}), 200); s.assertEqual(s.post('/v1/pose', {'name': '零(土台 0°)'}), 409)      # 移動中は重ねない
        s.assertEqual(s.post('/v1/target', {'deg': Z, 'source': 'gui'}), 409); s.assertEqual(s.post('/v1/jog', {'joint': 0, 'deg': 1, 'source': 'gui'}), 409)      # 別の操作は入れない
        s.c.model.phase = 'ready'; s.assertIn('姿勢へ移動中', '、'.join(s.c.model.check())); s.c.model.phase = 'idle'; s.post('/v1/stop', {})
    def test_モデル実行中に始まらない_移動中は始められない(s):
        s.mk(); s.post('/v1/torque', {'on': True}); s.post('/v1/pose', {'name': '1 手目で放す'}); time.sleep(.3); s.assertTrue(any('姿勢' in x for x in s.c.model.check())); s.post('/v1/stop', {})
    def test_ゆっくりが無くても20(s):
        s.start('x'); s.post('/v1/slow', {'on': False}); s.post('/v1/pose', {'name': '零(土台 0°)'}); s.assertTrue(s.wait_pose('arrived', 25))
        sp = [max(abs(x - y) for x, y in zip(a[1], b[1])) / (b[0] - a[0]) for a, b in zip(s.log, s.log[1:]) if .005 < b[0] - a[0] < .2]; s.assertLess(sorted(sp)[int(len(sp) * .99)], 21)
    def test_届かないとき(s):      # 腕が動かない(当たり)なら、着いたことにしない
        s.start('x'); s.arm.stuck = True; s.post('/v1/pose', {'name': '零(土台 0°)'}); t = time.time()
        while time.time() - t < 20 and s.st()['state'] != 'STOPPED': time.sleep(.1)
        j = s.st(); s.assertEqual(j['state'], 'STOPPED'); s.assertNotEqual(j['pose']['phase'], 'arrived'); s.assertIn(j['pose']['phase'], ('stopped', 'error'))
    # ---- T24b(安全の見直しの指摘 S1〜S3・M1〜M6・N1・N5・N6) ----
    def all_moves(s):
        import pose; from safety import Safety; P = list(s.poses().values()) + [[0.0, -98.5, 91.5, 34.4, 0.0, 95.0]]; lim = Safety().limits()
        for q0 in P:
            for q1 in P:
                if q0 is not q1: yield q0, q1, pose.Move(q0, q1, lim=lim)
    def heights(s, q):      # pose.py と別に、infer.fk・URDF の gripper_frame・EST_REL から(ハンドの先の高さ, 大のコマの底の高さ, ハンドの先の水平の位置)
        import infer, numpy as np; T = infer.fk(np.radians(q[:5])); g = T[:3, :3] @ np.array([-0.0079, -0.000218, -0.0981274]) + T[:3, 3]; c = T[:3, :3] @ np.array(infer.EST_REL['ring_l']) + T[:3, 3]
        return g[2], c[2] - .023, g[:2]
    def test_S1_回す段は棒とコマの山より30mm以上上(s):      # 棒の先 140 mm、3 段の山 15 + 3×46 = 153 mm(detector/geom.py)
        n = 0
        for q0, q1, m in s.all_moves():
            for name, a, b, d in m.segs:
                if name != '回す': continue
                for k in range(201):
                    tip, bot, _ = s.heights([x + (y - x) * k / 200 for x, y in zip(a, b)]); n += 1
                    s.assertGreaterEqual(tip, .140 + .030 - 1e-6, (q0, q1)); s.assertGreaterEqual(bot, .153 + .030 - 1e-6, (q0, q1))
        s.assertGreater(n, 10000)
    def test_S1_低い設定は断る(s):
        import pose; P = s.poses(); s.assertRaises(ValueError, pose.Move, P['零(土台 0°)'], P['1 手目で放す'], z_safe=.20)      # 手首 200 mm では、コマの底が 143 mm
    def test_S2_上げる下ろすは真上真下(s):
        worst = 0.0
        for q0, q1, m in s.all_moves():
            for name, fn, d in m.parts:
                if name == '回す': continue
                ref = s.heights(fn(0.0 if name == '上げる' else 1.0))[2]
                for k in range(101): worst = max(worst, float(((s.heights(fn(k / 100))[2] - ref) ** 2).sum() ** .5))
        s.assertLessEqual(worst * 1000, 2.0)
    def test_M2_回す段では握りを変えない(s):
        import pose; P = s.poses(); q0 = list(P['零(土台 0°)']); q0[5] = 3.0; m = pose.Move(q0, P['1 手目で放す'])
        for name, a, b, d in m.segs:
            if name != '下ろす': s.assertEqual((a[5], b[5]), (3.0, 3.0), name)
            else: s.assertEqual((a[5], b[5]), (3.0, 30.0))
    def test_S3_画面が落ちたら止まる(s):
        s.start('x'); s.c.t_gui = time.perf_counter()
        s.assertEqual(s.post('/v1/pose', {'name': '零(土台 0°)', 'gui': True}), 200); t = time.time()
        while time.time() - t < 1.0: s.c.t_gui = time.perf_counter(); time.sleep(.05)
        s.assertEqual(s.st()['pose']['phase'], 'moving'); s.assertEqual(s.st()['state'], 'MOVING')      # 画面が動いている間は続く
        t = time.time(); s.assertTrue(s.wait(lambda j: j['state'] == 'STOPPED', 3)); s.assertLess(time.time() - t, 1.5)
        j = s.st(); s.assertEqual(j['reason'], '画面の応答がない'); s.assertEqual(j['pose']['phase'], 'stopped')
    def wait(s, f, sec):
        t = time.time()
        while time.time() - t < sec:
            if f(s.st()): return True
            time.sleep(.05)
        return False
    def test_S3_画面が無いと始められない(s):
        s.mk(); s.post('/v1/torque', {'on': True}); s.assertEqual(s.post('/v1/pose', {'name': '零(土台 0°)', 'gui': True}), 409); s.assertEqual(s.post('/v1/pose', {'name': '零(土台 0°)', 'gui': 1}), 409)
    def test_M1_止まった直後に解いても続きを動かさない(s):
        s.start('x'); s.post('/v1/pose', {'name': '1 手目で放す'}); time.sleep(1.0)
        with s.c.lock:      # 当たりなどで safe.step が止めた周期と、次の周期の間に、別の画面が解除したことにする
            s.c.safe.stop('当たり', s.c.present); s.c.post('/v1/clear', {})
        time.sleep(.1); q = list(s.c.safe.cmd); time.sleep(1.5); s.assertEqual(s.st()['pose']['phase'], 'stopped'); s.assertLess(max(abs(a - b) for a, b in zip(s.c.safe.cmd, q)), .01)
    def test_M3_6秒で着かないときはその場で止める(s):
        P = s.poses(); q = P['零(土台 0°)']; s.mk(arm=MockArm(start=q)); r0 = s.arm.read; s.arm.read = lambda now: [v - (12.0 if i == 1 else 0.0) for i, v in enumerate(r0(now))]      # 肩だけ 12° 手前(Assist の上限 5° では埋まらない)で止まって見える腕
        s.post('/v1/torque', {'on': True}); time.sleep(.3); s.assertEqual(s.post('/v1/pose', {'deg': [q[0], q[1] + 0.0, q[2], q[3], q[4] + 3.0, q[5]]}), 200)
        s.assertTrue(s.wait(lambda j: j['pose']['phase'] != 'moving', 40)); j = s.st(); s.assertEqual(j['pose']['phase'], 'error'); s.assertIn('着かない', j['pose']['msg'])
        s.assertEqual(j['state'], 'STOPPED'); s.assertIn('着かない', j['reason']); s.assertLessEqual(s.c.safe.cmd[1], q[1] - 5)      # 目標のまま押し続けず、止めた時の今の角度(この腕は肩が 12° 手前に見え、Assist が 5° 足すので、指令は目標より 7° 手前)
    def test_M4_ずらしが残っていたら断る(s):
        s.mk(); s.post('/v1/torque', {'on': True})
        for k in ('dr', 'dt', 'dpz'):
            setattr(s.c, k, .004); s.assertEqual(s.post('/v1/pose', {'name': '零(土台 0°)'}), 409, k); setattr(s.c, k, 0.0)
        s.assertEqual(s.post('/v1/pose', {'name': '零(土台 0°)'}), 200); s.post('/v1/stop', {})
    def test_M6_保存で書けなくても腕は止めない(s):
        s.mk(); s.post('/v1/torque', {'on': True}); orig = SV.save_pan_zero
        def bad(kit, v): raise PermissionError('読み取り専用')
        SV.save_pan_zero = bad
        try: s.assertEqual(s.post('/v1/calib/pan_zero', {'deg': 1.0}), 409)
        finally: SV.save_pan_zero = orig
        time.sleep(.2); j = s.st(); s.assertEqual(j['state'], 'HOLD'); s.assertEqual(j['reason'], '')
    def test_N1_pose_は外から名乗れない(s):
        s.mk(); s.post('/v1/torque', {'on': True})
        for p in ('/v1/target', '/v1/jog', '/v1/release'): s.assertEqual(s.post(p, {'deg': Z, 'joint': 0, 'source': 'pose'}), 409, p)
    def test_N5_7手の途中では移動しない(s):
        s.mk(); s.post('/v1/torque', {'on': True}); s.c.model.phase, s.c.model.k = 'wait', 2; s.assertEqual(s.post('/v1/pose', {'name': '零(土台 0°)'}), 409); s.c.model.phase, s.c.model.k = 'idle', 0
    def test_N6_土台のプラスは右で_案は差を打ち消す(s):
        s.mk(); q = [10.0, 0.0, 40.0, -30.0, 90.0, 10.0]; q2 = [11.0] + q[1:]; d = lat_mm(q2, q); s.assertGreater(d, 0); s.assertAlmostEqual(d, SV.MM_PER_DEG, delta=.35)      # 土台 +1° → 右へ 約 4.9 mm(手の半径が 0.28 m でないぶん少し違う)
        diff = 6.0; pz = SV.pan_zero_proposal(diff); s.assertAlmostEqual(lat_mm([10.0 + pz] + q[1:], q) + diff, 0.0, delta=.05)      # 実物が右へ 6 mm → 零点を入れると fk の横が左へ戻り、差が 0 近くになる
    # ---- T24c(R1・R2) ----
    def test_R1_コマを握っていたら移動を断る_落とさない(s):
        s.mk(arm=MockArm(start=[0.0, -98.5, 91.5, 34.4, 0.0, 10.0])); s.post('/v1/torque', {'on': True}); time.sleep(.2)
        s.arm.stuck = True; s.c.safe.cmd[5] = -9.0; time.sleep(.6)      # 10° のコマを握った形(指令 −9°、実際 10° で動かない)
        with s.c.lock: s.assertTrue(s.c.safe.gripping(s.c.present[5]))
        s.assertEqual(s.post('/v1/pose', {'name': '零(土台 0°)'}), 409); time.sleep(1.0); j = s.st()
        s.assertEqual((j['state'], j['pose']['phase']), ('HOLD', 'idle')); s.assertEqual(s.c.safe.cmd[5], -9.0); s.assertIsNone(j['owner'])      # 断ったあとも、握る指令はそのまま(落とさない)
    def test_R1_握っていなければ動く(s):
        s.mk(); s.post('/v1/torque', {'on': True}); time.sleep(.3); s.assertEqual(s.post('/v1/pose', {'name': '零(土台 0°)'}), 200); s.post('/v1/stop', {})
    def test_R2_土台が着くまで下ろさない(s):
        P = s.poses(); s.mk(arm=MockArm(start=P['零(土台 0°)'])); r0 = s.arm.read; s.arm.read = lambda now: [v - (12.0 if i == 0 else 0.0) for i, v in enumerate(r0(now))]      # 土台が 12° 手前に見える腕(Assist は土台を直さない)
        s.post('/v1/torque', {'on': True}); time.sleep(.3); s.assertEqual(s.post('/v1/pose', {'name': '1 手目で放す'}), 200); seen = []; zmin = 9.0
        t = time.time()
        while time.time() - t < 40 and s.st()['pose']['phase'] == 'moving':
            p = s.st()['pose']['stage']; seen.append(p); zmin = min(zmin, lift_z(list(s.c.safe.cmd))); time.sleep(.05)
        j = s.st(); s.assertEqual(j['pose']['phase'], 'error'); s.assertEqual(j['state'], 'STOPPED'); s.assertIn('土台', j['reason']); s.assertNotIn('下ろす', seen)
        s.assertGreater(lift_z(list(s.c.safe.cmd)), .24)      # 下ろす段へ進まず、高いまま止まった
    def test_R2_待ちには上限(s):
        s.assertGreater(SV.POSE_GATE_WAIT, 0); s.assertLessEqual(SV.POSE_GATE_WAIT, 5)
class Kaku38(unittest.TestCase):
    """(T38)lift.up の dr の符号の誤り(copysign が dr の符号を捨てた)を直したこと。負の dr(内へ寄せる)は、手先の水平の距離を減らす"""
    QS = ([0.0, -20.0, 20.0, 0.0, 92.0, 10.0], [61.0, 0.6, 42.6, -38.2, 92.9, 10.0], [-60.0, 26.2, 40.9, -62.3, 93.2, 30.0])
    GOLD = {(0, 0.008): [0.0, -16.048073429, 16.288386986, -0.240313557], (0, 0.0165): [0.0, -11.848687675, 12.087780965, -0.239093291], (1, 0.008): [61.0, 3.897441049, 38.262535517, -37.159976566],
            (1, 0.0165): [61.0, 7.348748808, 33.526247519, -35.874996327], (2, 0.008): [-60.0, 28.097129102, 36.584842088, -59.88197119], (2, 0.0165): [-60.0, 30.226037266, 31.861821475, -57.28785874]}      # 直す前の up() の正の dr の値(変わらないこと)
    def r(s, q):
        import infer, numpy as np; T = infer.fk(np.radians(q[:5])); return math.hypot(T[0, 3] - infer.PAN_X, T[1, 3])      # 手首の軸(lift の「手先」)の、回る軸からの水平の距離
    def test_負のdrで水平の距離が減り_正で増える(s):
        for q in s.QS:      # 土台 0°・+61°・−60°。腕の面の中の動きなので、土台の角度は関係しない
            r0 = s.r(q)
            for mm in (8.0, 16.5, 5.0):
                s.assertAlmostEqual((s.r(lift.up(q, 0.0, mm / 1000)) - r0) * 1000, mm, delta=.05, msg=(q[0], mm)); s.assertAlmostEqual((s.r(lift.up(q, 0.0, -mm / 1000)) - r0) * 1000, -mm, delta=.05, msg=(q[0], -mm))
    def test_上と奥行きを同時に(s):
        for q in s.QS:
            u = lift.up(q, .01, -.008); s.assertAlmostEqual((s.r(u) - s.r(q)) * 1000, -8.0, delta=.1); s.assertAlmostEqual((lift.hand_z(u) - lift.hand_z(q)) * 1000, 10.0, delta=.05)
    def test_downはupの逆(s):
        for q in s.QS:
            for dz, dr in ((0, .008), (0, -.008), (.01, -.012), (.004, .0165), (0, -.0165)):
                for a, b in zip(lift.down(lift.up(q, dz, dr), dz, dr), q): s.assertAlmostEqual(a, b, delta=2e-5, msg=(q[0], dz, dr))
    def test_正のdrは今までと同じ(s):
        for (i, mm), g in s.GOLD.items():
            for a, b in zip(lift.up(s.QS[i], 0.0, mm)[:4] if False else lift.up(s.QS[i], 0.0, mm)[:4], g): s.assertAlmostEqual(a, b, places=7, msg=(i, mm))
    def test_負のdrはもう正と同じ値にならない(s):
        for i, q in enumerate(s.QS): s.assertGreater(max(abs(a - b) for a, b in zip(lift.up(q, 0.0, -.008), lift.up(q, 0.0, .008))), 1.0)      # 前は、完全に同じ値だった
    def test_サーバーのupでもdrが効く(s):
        import server as SVx; q = s.QS[0]; c = SV.Controller.__new__(SV.Controller); c.dz, c.dpz, c.dr, c.dt, c.pan_zero, c.cmo = 0.0, 0.0, -.008, 0.0, 0.0, [0.0, 0.0, 0.0]
        s.assertAlmostEqual((s.r(c.up(q)) - s.r(q)) * 1000, -8.0, delta=.05); c.dr = .008; s.assertAlmostEqual((s.r(c.up(q)) - s.r(q)) * 1000, 8.0, delta=.05)
        for a, b in zip(c.down(c.up(q)), q): s.assertAlmostEqual(a, b, delta=2e-5)
def pose_z_safe():
    import pose; return pose.Z_SAFE
def lat_mm(q, q0):
    """(T16)関節の角度 q0 → q で、手先の向きが回る軸の回りに回った量を、棒の所(回る軸から geom の R = 0.28 m)の横の mm にする。腕から見て右 +"""
    import infer, numpy as np; a = [math.atan2(p[1], p[0] - infer.PAN_X) for p in (infer.fk(np.radians(x[:5]))[:3, 3] for x in (q, q0))]
    return -(a[0] - a[1]) * 0.28 * 1000      # 上から見て左回り(y が増える向き)が左。棒 −60° は y < 0 で右
def lift_z(q): import lift; return lift.hand_z(q)
class Kaku28(unittest.TestCase):
    """(2026-12-14 T28)pan_zero_deg を起動し直さずに効かせる。OFF はすぐ・HOLD は 0.5°/秒 で近づける・MOVING と STOPPED は待つ"""
    mk, tearDown, post, st = Kaku24.mk, Kaku24.tearDown, Kaku24.post, Kaku24.st
    def sample(s, sec, dt=0.05):
        out = []; t0 = time.perf_counter()
        while time.perf_counter() - t0 < sec: out.append((time.perf_counter(), s.c.pan_zero)); time.sleep(dt)
        return out
    def rate(s, out, w=8): return max(abs(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(out, out[w:]))      # 0.4 秒の窓で測る(1 回ごとの時刻のゆらぎを避ける)
    def test_OFFならすぐ効く(s):
        s.mk(); s.assertEqual(s.post('/v1/calib/pan_zero', {'deg': 2.0}), 200); time.sleep(.2)
        j = s.st()['calib']; s.assertEqual(s.c.pan_zero, 2.0); s.assertEqual((j['pan_zero_deg'], j['pan_zero_target'], j['pan_zero_ramping'], j['pending']), (2.0, 2.0, False, False))
    def test_HOLDは毎秒0_5度を越えない(s):
        s.mk(); s.post('/v1/torque', {'on': True}); time.sleep(.2); c0 = list(s.c.safe.cmd); s.assertEqual(s.post('/v1/calib/pan_zero', {'deg': 2.0}), 200)
        out = s.sample(1.5); j = s.st()['calib']
        s.assertLessEqual(s.rate(out), 0.5 * 1.15); s.assertGreater(s.rate(out), 0.3)      # 上限は守り、実際に動いている(周期のゆらぎの余裕 15 %)
        s.assertTrue(0.4 < s.c.pan_zero < 0.9, s.c.pan_zero); s.assertTrue(j['pan_zero_ramping']); s.assertEqual(j['pan_zero_target'], 2.0); s.assertTrue(j['pending'])
        s.assertEqual(s.c.safe.cmd, c0)      # 見かけの指令(保持の位置)は変えない。変わるのは送る角度だけ
        time.sleep(3.2); j = s.st()['calib']; s.assertEqual(s.c.pan_zero, 2.0); s.assertFalse(j['pan_zero_ramping']); s.assertFalse(j['pending'])
        s.assertAlmostEqual(s.c.present[0], c0[0], delta=0.3)      # 腕は 2° 動いたが、見かけの角度は保たれる
    def test_負の向きも同じ速さ(s):
        s.mk('[calib]\npan_zero_deg = 1.0\n'); s.post('/v1/torque', {'on': True}); time.sleep(.2); s.post('/v1/calib/pan_zero', {'deg': -1.0}); out = s.sample(1.2)
        s.assertLessEqual(s.rate(out), 0.5 * 1.15); s.assertTrue(0.2 < s.c.pan_zero < 0.8, s.c.pan_zero)
    def test_MOVINGの間は動かない(s):
        s.mk(); s.post('/v1/torque', {'on': True}); time.sleep(.2); s.post('/v1/calib/pan_zero', {'deg': 2.0}); time.sleep(.5); s.post('/v1/target', {'deg': [20] + Z[1:], 'source': 'g'}); time.sleep(.1)
        s.assertEqual(s.st()['state'], 'MOVING'); v = s.c.pan_zero
        for _ in range(8): s.post('/v1/target', {'deg': [20] + Z[1:], 'source': 'g'}); time.sleep(.1)      # 指令を送り続ける(途切れると止まる)
        s.assertEqual(s.st()['state'], 'MOVING'); s.assertEqual(s.c.pan_zero, v); j = s.st()['calib']; s.assertFalse(j['pan_zero_ramping']); s.assertTrue(j['pending'])
        s.post('/v1/release', {'source': 'g'}); time.sleep(.6); s.assertGreater(s.c.pan_zero, v + 0.1)      # 止まったら続きを近づける
    def test_方策の実行中と姿勢への移動中は動かない(s):
        s.mk(); s.post('/v1/torque', {'on': True}); time.sleep(.2); s.post('/v1/calib/pan_zero', {'deg': 2.0}); s.c.model.phase = 'running'; time.sleep(.2); v = s.c.pan_zero; time.sleep(.6)
        s.assertEqual(s.c.pan_zero, v); s.c.model.phase = 'idle'; s.c._pose_step = lambda now: None; s.c.pose_move = object(); time.sleep(.6); s.assertEqual(s.c.pan_zero, v); s.c.pose_move = None
        time.sleep(.5); s.assertGreater(s.c.pan_zero, v + 0.1)
    def test_STOPPEDでやめる(s):
        s.mk(); s.post('/v1/torque', {'on': True}); time.sleep(.2); s.post('/v1/calib/pan_zero', {'deg': 2.0}); time.sleep(.6); s.assertTrue(s.st()['calib']['pan_zero_ramping'])
        s.post('/v1/stop', {}); time.sleep(.1); v = s.c.pan_zero; s.assertEqual(s.st()['state'], 'STOPPED'); time.sleep(.8)
        j = s.st()['calib']; s.assertEqual(s.c.pan_zero, v); s.assertTrue(0 < v < 2.0); s.assertFalse(j['pan_zero_ramping']); s.assertTrue(j['pending'])      # その場でやめ、残りは待つ
        s.post('/v1/clear', {}); time.sleep(.6); s.assertGreater(s.c.pan_zero, v + 0.1)      # 保持へ戻れば続ける
    def test_STOPPEDから脱力するとすぐ効く(s):
        s.mk(); s.post('/v1/torque', {'on': True}); time.sleep(.2); s.post('/v1/calib/pan_zero', {'deg': 2.0}); s.post('/v1/stop', {}); time.sleep(.2)
        s.assertEqual(s.post('/v1/torque', {'on': False}), 200); time.sleep(.2); s.assertEqual(s.c.pan_zero, 2.0); s.assertFalse(s.st()['calib']['pending'])
    def test_0のときは今までと同じ(s):
        s.mk(); s.post('/v1/torque', {'on': True}); time.sleep(.3); j = s.st()['calib']; q = [10.0, 20.0, 30.0, -40.0, 50.0, 60.0]
        s.assertEqual((s.c.pan_zero, j['pan_zero_target'], j['pan_zero_ramping'], j['pending']), (0.0, 0.0, False, False)); s.assertEqual(s.c.up(q), q); s.assertEqual(s.c.down(q), q)
        s.assertFalse(os.path.exists(os.path.join(s.c.dir or '/nonexistent', 'pan_zero.csv')))
    def test_起動の値はそのまま効いている(s):
        s.mk('[calib]\npan_zero_deg = 1.5\n'); s.post('/v1/torque', {'on': True}); time.sleep(.3); j = s.st()['calib']; s.assertEqual((s.c.pan_zero, j['pan_zero_ramping'], j['pending']), (1.5, False, False))
    def test_ステップ関数の算術(s):
        s.mk(); c = s.c; c.pan_zero_saved = 2.0; c.safe.arm_on(c.present); c.pan_zero_t = None
        with c.lock:
            c._pan_zero_step(100.0); c._pan_zero_step(100.1); s.assertAlmostEqual(c.pan_zero, 0.05, 9); c._pan_zero_step(103.0); s.assertAlmostEqual(c.pan_zero, 0.10, 9)      # 1 回の間隔は 0.1 秒で頭打ち(止まっていた後に跳ばない)
            for i in range(60): c._pan_zero_step(103.1 + 0.1 * i)
            s.assertEqual(c.pan_zero, 2.0)
    @unittest.skip('後の版の部品(recmeta)を使う')
    def test_記録に残る(s):
        import recmeta
        s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/'); open(s.kit + '/config/local.toml', 'w').write('[calib]\npan_zero_deg = 0.5\n')
        s.arm = MockArm(); s.c = SV.Controller(s.arm, s.kit); s.h = SV.make(s.c, 0); s.u = f'http://127.0.0.1:{s.h.server_port}'; threading.Thread(target=s.h.serve_forever, daemon=True).start(); time.sleep(.2)
        s.post('/v1/torque', {'on': True}); time.sleep(.2); t0 = time.time(); s.post('/v1/calib/pan_zero', {'deg': 1.5}); time.sleep(2.6); s.c.f.flush()
        m = json.load(open(s.c.dir + '/meta.json', encoding='utf-8')); s.assertEqual(m['config']['calib']['pan_zero_deg'], 0.5)      # meta.json は回の始めの値
        rows = list(csv.DictReader(open(s.c.dir + '/pan_zero.csv', encoding='utf-8'))); s.assertGreaterEqual(len(rows), 3); s.assertEqual(rows[-1]['event'], 'done'); s.assertEqual(float(rows[-1]['value']), 1.5)
        s.assertEqual(recmeta.pan_zero_at(s.c.dir, t0 - 5), 0.5); s.assertEqual(recmeta.pan_zero_at(s.c.dir, time.time()), 1.5)
        mid = recmeta.pan_zero_at(s.c.dir, t0 + 1.0); s.assertTrue(0.7 < mid < 1.3, mid)
if __name__ == '__main__': unittest.main(verbosity=1, warnings='ignore')
