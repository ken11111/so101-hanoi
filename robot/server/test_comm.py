"""(T33)腕への書き込みの失敗に強いこと。python server/test_comm.py   模擬サーボ(FakePort)。書き込みの失敗は、write が OSError・PermissionError を出す形で作る"""
import csv, json, os, shutil, sys, tempfile, time, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_sts as A, server as SV; from fake_sts import FakePort
import test_arm as TA
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
class Flaky:
    """port.write を、n 回だけ(または続けて)失敗させる。pyserial が COM に書けなかったときの形(WriteFile failed (PermissionError(13, …)))"""
    def __init__(s, port): s.p = port; s.fail = 0; s.calls = 0; s.orig = port.write; port.write = s.write
    def write(s, b):
        s.calls += 1
        if s.fail > 0: s.fail -= 1; raise PermissionError(13, 'アクセスが拒否されました。', None, 5)
        return s.orig(b)
def goal_writes(p): return [x for x in p.log if x[1] == 42]
class Bus(unittest.TestCase):
    def test_sync_writeは同じ周期で2回までやり直す(s):
        p = FakePort(); f = Flaky(p); b = A.Bus(p)
        f.fail = 2; b.sync_write(42, 2, [2000] * 6); s.assertEqual(len(goal_writes(p)), 6); s.assertEqual(b.retried, 2)      # 2 回失敗したあと、3 回目で届く
        f.fail = 3
        with s.assertRaises(IOError) as e: b.sync_write(42, 2, [2000] * 6)
        s.assertIn('書き込み', str(e.exception)); s.assertEqual(f.calls, 3 + 3)      # 3 回で諦める(それ以上、時間をかけない)
    def test_やり直しは時間に上限(s):
        p = FakePort(); f = Flaky(p); b = A.Bus(p); real = p.write
        def slow(x): time.sleep(.06); raise PermissionError(13, 'x')
        p.write = slow; t = time.perf_counter()
        with s.assertRaises(IOError): b.sync_write(42, 2, [2000] * 6, budget=.08)
        s.assertLess(time.perf_counter() - t, .25)      # 制御の周期(鍵を持ったまま)を長く止めない
    def test_同じ内容を送り直すだけ(s):
        """sync_write は返事が無い。目標は絶対の位置なので、2 回届いても同じ"""
        p = FakePort(); b = A.Bus(p); b.sync_write(42, 2, [1234] * 6); b.sync_write(42, 2, [1234] * 6); s.assertEqual({v for _, a, v in goal_writes(p)}, {1234})
class Comm(unittest.TestCase):
    def setUp(s):
        s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/'); s.c = SV.Controller(SV.MockArm(), s.kit); s.c.post('/v1/arm/connect', {'kind': 'fake'}); s.p = s.c.arm.bus.p
        TA.T.home(s) if False else None
        s.P('homing/start')
        with s.c.lock:
            for x in s.p.s: x.pos = float(x.c)
            s.P('homing/middle')
        s.P('mock', hand=True); time.sleep(4); s.P('mock', hand=False); s.P('homing/finish'); time.sleep(.2)
        s.f = Flaky(s.c.arm.bus.p); s.P('torque', on=True); time.sleep(.3)
        import fake_sts; s._fp = fake_sts.FakePort; fake_sts.FakePort = lambda: s.p      # つなぎ直しても、同じ模擬サーボ(原点の値がサーボに残っている実機と同じ)
        s.sw = [0]; bus = s.c.arm.bus; o = bus.sync_write
        def cnt(*a, **k): s.sw[0] += 1; return o(*a, **k)
        bus.sync_write = cnt
    def tearDown(s):
        import fake_sts; fake_sts.FakePort = s._fp; s.c.close(); shutil.rmtree(s.kit, ignore_errors=True)
    def P(s, p, **d): return s.c.post('/v1/' + p, d)
    def ng(s, text, p, **d):
        with s.assertRaises(ValueError) as e: s.P(p, **d)
        s.assertIn(text, str(e.exception))
    def events(s):
        f = s.c.dir + '/events.csv'
        return list(csv.reader(open(f, encoding='utf-8')))[1:] if os.path.exists(f) else []
    def test_一瞬の失敗では止まらない(s):
        s.assertEqual(s.c.safe.state, 'HOLD'); s.f.fail = 1; time.sleep(.3); s.assertEqual(s.c.safe.state, 'HOLD'); s.assertEqual(s.c.err, ''); s.assertFalse(s.c.arm.comm_down)
        s.f.fail = 2; time.sleep(.3); s.assertEqual(s.c.safe.state, 'HOLD'); s.assertTrue(any('やり直' in e[2] for e in s.events()), s.events())      # やり直したことは記録に残る
    def test_数周期だけ続けて失敗しても止まらない(s):
        s.f.fail = 3 * 2; time.sleep(.4); s.assertEqual(s.c.safe.state, 'HOLD'); s.assertFalse(s.c.arm.comm_down); s.assertEqual(s.c.arm.wbad, 0)      # 2 周期(各 3 回)失敗 → そのあと戻った
        s.assertTrue(any('戻った' in e[2] for e in s.events()), s.events())
    def test_続く失敗では止まって指令を出さない(s):
        s.f.fail = 10 ** 9; s.assertTrue(TA.wait(lambda: s.c.safe.state == 'STOPPED', 2)); j = s.c.status()
        s.assertIn('腕への送信に失敗', j['reason']); s.assertIn('USB', j['reason']); s.assertIn('つなぎ直す', j['error']); s.assertTrue(j['link']['comm_down']); s.assertTrue(j['link']['lost'])
        n = len(goal_writes(s.p)); c0 = s.sw[0]; time.sleep(.5); s.assertEqual(len(goal_writes(s.p)), n); s.assertEqual(s.sw[0], c0)      # 止まったあとは、指令を出さない(送ろうともしない)
        s.assertTrue(any('送信に失敗' in e[2] for e in s.events()), s.events()); s.assertEqual(s.c.err.count('つなぎ直す') > 0, True)
        s.f.fail = 0; s.ng('トルクを入れ直す', 'clear'); time.sleep(.4); s.assertEqual(len(goal_writes(s.p)), n); s.assertEqual(s.c.safe.state, 'STOPPED')      # ポートが戻っても、解除はできない(lost)。トルクを入れ直すまで、指令を出さない
        s.P('torque', on=False); s.P('torque', on=True); time.sleep(.3); s.assertGreater(len(goal_writes(s.p)), n); s.assertFalse(s.c.status()['link']['comm_down'])
    def test_つなぎ直す(s):
        s.assertRaises(ValueError, s.P, 'arm/reconnect'); s.f.fail = 10 ** 9; s.assertTrue(TA.wait(lambda: s.c.safe.state == 'STOPPED', 2))
        s.f.fail = 0; s.P('arm/reconnect'); time.sleep(.3); j = s.c.status(); s.assertEqual(j['state'], 'OFF'); s.assertFalse(j['link']['comm_down']); s.assertEqual(j['link']['cal'], 'ok'); s.assertEqual(j['error'], ''); s.assertIsNotNone(s.c.present)
        p2 = s.c.arm.bus.p; n0 = len(goal_writes(p2)); s.assertIsNot(s.c.arm.bus, None); s.ng('', 'target', deg=[0] * 6); time.sleep(.5); s.assertEqual(len(goal_writes(p2)), n0)      # つなぎ直しても、トルクを入れ直すまで指令を出さない
        s.P('torque', on=True); time.sleep(.3); s.assertEqual(s.c.safe.state, 'HOLD'); s.assertGreater(len(goal_writes(p2)), n0)
        s.assertTrue(any('つなぎ直' in e[2] or 'つなぎ直' in e[1] for e in s.events()), s.events())
    def test_つなぎ直す前に腕の角度とトルクを読み直す(s):
        s.f.fail = 10 ** 9; s.assertTrue(TA.wait(lambda: s.c.safe.state == 'STOPPED', 2)); s.f.fail = 0; old = s.c.arm; s.P('arm/reconnect'); time.sleep(.2); a = s.c.arm; s.assertIsNot(a, old); s.assertEqual(a.on, [True] * 6)      # 新しい腕から、サーボのトルクの状態を読む(サーボは入ったまま)
        j = s.c.status(); s.assertEqual((j['state'], j['link']['torque']), ('OFF', True))      # 画面にも「サーボは入っている」と出る。それでも、人がトルクを入れ直すまで指令は出さない; s.assertLess(time.perf_counter() - s.c.t_read, .3)
    def test_通信が切れていないときは_つなぎ直さない(s): s.ng('', 'arm/reconnect')
    def test_モデルの途中では_つなぎ直さない(s):
        s.f.fail = 10 ** 9; s.assertTrue(TA.wait(lambda: s.c.safe.state == 'STOPPED', 2)); s.c.model.phase = 'running'; s.ng('モデル', 'arm/reconnect'); s.c.model.phase = 'idle'
if __name__ == '__main__': unittest.main()
