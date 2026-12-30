"""python server/test_arm.py — 実機用の通信と原点合わせを、模擬サーボで確かめる。LeRobot があれば、同じサーボを読ませて比べる"""
import csv, glob, json, os, pty, shutil, sys, tempfile, threading, time, tty, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_sts as A, server as SV; from fake_sts import FakePort; from homing import save; from safety import JOINTS
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
def wait(f, sec):
    t = time.time()
    while time.time() - t < sec:
        if f(): return True
        time.sleep(.02)
    return False
class T(unittest.TestCase):
    def setUp(s):
        s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/'); s.c = SV.Controller(SV.MockArm(), s.kit); s.c.post('/v1/arm/connect', {'kind': 'fake'}); s.p = s.c.arm.bus.p
    def tearDown(s): s.c.close(); shutil.rmtree(s.kit)
    def P(s, p, **d): return s.c.post('/v1/' + p, d)
    def ng(s, text, p, **d):
        with s.assertRaises(ValueError) as e: s.P(p, **d)
        s.assertIn(text, str(e.exception))
    def home(s):
        s.P('homing/start')
        with s.c.lock:
            for x in s.p.s: x.pos = float(x.c)
            s.P('homing/middle')
        s.P('mock', hand=True); time.sleep(6); s.P('mock', hand=False); s.P('homing/finish')
    def test_つないだだけでは書かない(s): time.sleep(1.5); s.assertEqual(s.p.log, []); s.ng('原点合わせ', 'torque', on=True); s.assertEqual(s.p.log, [])
    def test_原点合わせから動かすまで(s):
        s.home(); s.assertEqual(s.c.arm.cal_state, 'ok', s.c.homing.msg); time.sleep(.1); f = json.load(open(s.c.arm.file))
        for j, sp in zip(JOINTS, [220, 200, 193, 190, None, 110]): m = f['motors'][j]; w = (m['range_max'] - m['range_min']) * 360 / 4095; s.assertLess(abs(w - sp), 4) if sp else s.assertEqual((m['range_min'], m['range_max']), (0, 4095))
        n = len(s.p.log); q = list(s.c.present); s.P('torque', on=True); L = s.p.log[n:]; g = [i for i, x in enumerate(L) if x[1] == 42]; t = [i for i, x in enumerate(L) if x[1:] == (40, 1)]
        s.assertEqual(len(t), 6); s.assertLess(max(g[:6]), min(t)); s.assertTrue({(6, 16, 500), (6, 28, 250), (6, 36, 25), (6, 48, 500)} <= set(L))      # 目標 → トルク の順。ハンドの保護
        time.sleep(.4); s.assertLess(max(abs(a - b) for a, b in zip(q, s.c.present)), 1)                      # 入れても動かない
        a = s.c.present[0]; d = 1 if a < 0 else -1      # 原点合わせの動き(模擬サーボの sin)で、土台が止まる所は時刻しだい(−108〜+108°)。端(±109°)へ向かって押すと、範囲で止まって 10° 動かない(2026-12-14 に発覚。前からのばらつき)ので、中へ向かって押す
        for _ in range(20): s.P('jog', joint=0, deg=d, source='gui'); time.sleep(.05)
        s.P('release', source='gui'); time.sleep(.5); s.assertGreater(d * (s.c.present[0] - a), 10); s.assertEqual(s.c.safe.state, 'HOLD')
        s.P('torque', on=False); s.assertFalse(any(x.m[40] for x in s.p.s)); s.assertEqual(s.c.safe.state, 'OFF')
        k = s.c.status()['link']; s.assertEqual((k['cal'], k['torque'], k['temp_max'][0]), ('ok', False, 70.0)); m = json.load(open(s.c.dir + '/meta.json')); s.assertEqual(m['calibration']['motors'], f['motors'])
    def test_別の腕の原点では動かさない(s):
        s.home(); s.P('arm/connect', kind='none'); p = FakePort(); s.c.arm = A.StsArm(p, 'x', s.c.kit + '/config/arms/fake.json', 'fake'); time.sleep(.1); s.assertEqual(s.c.arm.cal_state, 'mismatch'); s.ng('違う', 'torque', on=True); s.assertEqual(p.log, [])
    def test_合わせ直しても前のファイルが残る(s):
        s.home(); s.home(); d = s.kit + '/config/arms/'; s.assertEqual(len(glob.glob(d + 'fake_old_*')), 1); s.assertGreaterEqual(len(glob.glob(d + 'servo_backup_*')), 1)
        s.P('homing/zero', sign=[1, -1, 1, 1, 1], offset=[2.0, 0, 0, 0, 0]); s.assertEqual(s.c.arm.u.sign[1], -1); s.home(); s.assertEqual(s.c.arm.u.sign[1], -1); s.assertEqual(s.c.arm.u.offset[0], 0); s.assertEqual(len(glob.glob(d + 'fake_old_*')), 3); s.ng('±30', 'homing/zero', sign=[1] * 5, offset=[99] * 5)
    def test_やめると元に戻る(s):
        b = s.c.arm.regs(); s.P('homing/start'); s.P('homing/middle'); s.assertNotEqual(s.c.arm.regs(), b); s.ng('途中', 'torque', on=True); s.P('homing/cancel'); s.assertEqual(s.c.arm.regs(), b)
    def test_動かし足りない(s): s.P('homing/start'); s.P('homing/middle'); time.sleep(.1); s.ng('足りない', 'homing/finish'); s.P('homing/cancel')
    def test_境目をまたぐ(s):
        s.P('homing/start'); s.P('homing/middle')
        with s.c.lock: s.c.homing.feed([10] * 6); s.c.homing.feed([4090] * 6)
        s.ng('境目', 'homing/finish'); s.P('homing/cancel')
    def test_返事が欠けても続く(s):
        s.home(); time.sleep(.1); s.P('torque', on=True); s.p.drop = 5; time.sleep(.5); s.assertEqual(s.c.safe.state, 'HOLD')
    def test_電源が切れて戻っても飛び出さない(s):
        s.home(); time.sleep(.1); s.P('torque', on=True); s.p.dead = True; s.assertTrue(wait(lambda: s.c.safe.state == 'STOPPED', 1)); time.sleep(.8)
        with s.c.lock: s.p.power_cycle(); s.p.log.clear(); s.p.dead = False
        time.sleep(1.5); s.assertEqual(s.p.log, []); s.ng('脱力', 'clear'); s.P('torque', on=False); s.P('torque', on=True); s.assertEqual(s.c.safe.state, 'HOLD')
    def test_トルクが抜けたら止まる(s):
        s.home(); time.sleep(.1); s.P('torque', on=True); s.p.s[2].m[40] = 0; s.assertTrue(wait(lambda: s.c.safe.state == 'STOPPED', 1.5)); s.assertIn('トルクが抜けた', s.c.safe.reason)
    def test_途中でトルクが入れられなければ全部切る(s):
        s.home(); time.sleep(.1); w = s.p._w
        def bad(x, a, d): None if (x.m[5], a, bytes(d)) == (4, 42, bytes(d)) else w(x, a, d)      # ID 4 だけ目標が書けない
        s.p._w = bad; s.ng('目標の角度を書けない', 'torque', on=True); s.assertFalse(any(x.m[40] for x in s.p.s)); s.assertEqual(s.c.safe.state, 'OFF')
    def test_脱力できないときは知らせる(s):
        s.home(); time.sleep(.1); s.P('torque', on=True); s.p.dead = True; s.ng('電源を切って', 'torque', on=False); s.assertEqual(s.c.safe.state, 'STOPPED')
    def test_動作中はつなぎ替えない(s): s.home(); time.sleep(.1); s.P('torque', on=True); s.ng('先に脱力', 'arm/connect', kind='mock'); s.ng('脱力', 'homing/start')
    def test_無いポート(s): s.ng('つなげない', 'arm/connect', kind='real', port='COM99'); s.assertEqual(s.c.arm.name, 'none'); s.ng('', 'torque', on=True); s.P('arm/connect', kind='mock'); time.sleep(.1); s.P('torque', on=True)
    def test_前回のトルクが残っていたら(s):
        s.home(); s.P('arm/connect', kind='none')
        p = FakePort()
        for a, b in zip(p.s, s.p.s): a.m[:] = b.m; a.pos = b.pos; a.m[40] = 1; a.set(42, A.u16(b.m, 56))
        s.c.arm = A.StsArm(p, 'x', s.kit + '/config/arms/fake.json', 'fake'); time.sleep(.1); s.assertTrue(s.c.status()['link']['torque']); s.assertEqual(p.log, []); s.ng('先に脱力', 'arm/connect', kind='mock'); s.P('torque', on=False); s.assertFalse(any(x.m[40] for x in p.s))
    def test_LeRobotと同じ(s):
        try: from lerobot.motors.feetech import FeetechMotorsBus; from lerobot.motors import Motor, MotorNormMode as N, MotorCalibration as C
        except ImportError: s.skipTest('LeRobot がない')
        s.home(); time.sleep(.1); f = json.load(open(s.c.arm.file)); arm, p = s.c.arm, s.p; s.c.arm = A.NoArm(); m, sl = pty.openpty(); tty.setraw(sl); tty.setraw(m)
        def pump():
            b = b''
            while True:
                try: b += os.read(m, 256)
                except OSError: return
                while len(b) >= 4 and len(b) >= b[3] + 4:
                    k, b = b[:b[3] + 4], b[b[3] + 4:]; p.reset_input_buffer(); p.write(k); os.write(m, p.out) if p.out else None
        threading.Thread(target=pump, daemon=True).start()
        b = FeetechMotorsBus(os.ttyname(sl), {j: Motor(i + 1, 'sts3215', N.DEGREES if i < 5 else N.RANGE_0_100) for i, j in enumerate(JOINTS)}, {j: C(**f['motors'][j]) for j in JOINTS})
        b.connect(); s.assertTrue(b.is_calibrated); v = b.sync_read('Present_Position'); q = s.c.present = arm.read(0); w = arm.u.to_robot(q); d = max(abs(v[j] - x) for j, x in zip(JOINTS, w)); s.assertLess(d, .1)
        t = dict(zip(JOINTS, [10.0, -20.0, 30.0, -40.0, 50.0, 60.0])); b.sync_write('Goal_Position', t); time.sleep(.1); g = [A.u16(x.m, 42) for x in p.s]; e = arm.to_raw(arm.u.to_sim(list(t.values()))); s.assertLessEqual(max(abs(a - c) for a, c in zip(g, e)), 1); b.port_handler.closePort(); print('LeRobot との差', round(d, 4), '度 / 目標の差', max(abs(a - c) for a, c in zip(g, e)), '目盛り')
if __name__ == '__main__': unittest.main(verbosity=1, warnings='ignore')
