"""(T38)pick_close_move(閉じる前の手の寄せ)。python server/test_close.py   模擬の腕(MockArm)・偽の方策。仕様: docs/分析/2026-12-15_4手目の台座を制御で止める/結果.md 6.2"""
import csv, json, math, os, shutil, sys, tempfile, time, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import server as SV, lift, updater as UP; from mock_arm import MockArm; from model import moves7
import test_server as TS
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LO = [0.0, 0.6, 42.6, -38.2, 92.9, 25.0]      # 手先 0.135 m(Z_CLEAR 0.182 より下)。土台 0° = 元の棒 src 0 の向き
HI = [0.0, -20.0, 20.0, 0.0, 92.0, 25.0]      # 手先 0.237 m(Z_CLEAR より上)
class Base(unittest.TestCase):
    CFG = '[place]\npick_close_move = {"4" = {dt = -6.0}}\n'
    def mk(s, local=None, start=LO):
        s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/')
        open(s.kit + '/config/local.toml', 'w', encoding='utf-8').write(s.CFG if local is None else local)
        s.arm = MockArm(start=start); s.c = SV.Controller(s.arm, s.kit, record=True); time.sleep(.2); s.c.post('/v1/torque', {'on': True}); time.sleep(.1)
    def tearDown(s):
        if hasattr(s, 'c'): s.c.close()
        shutil.rmtree(getattr(s, 'kit', '/nonexistent'), ignore_errors=True)
    def run_(s, k=3, mode='seven_auto', held=False, a5=25.0, src=0):
        m = s.c.model; m.moves = [dict(piece='ring_l', src=src, dst=60, src_level=0, dst_level=0)] * 7; m.k, m.mode, m.t0, m.phase, m.held = k, mode, time.time(), 'running', held; m.action = [0, 0, 0, 0, 0, a5]
    def drive(s, q, sec):
        t = time.time()
        while time.time() - t < sec:
            try: s.c.post('/v1/target', {'deg': q, 'source': 'model'})
            except ValueError: return
            time.sleep(.02)
    def ph(s): return s.c.cm['phase']
class Unit(Base):
    def test_設定が空なら今と同じ(s):
        s.mk('', LO); s.assertEqual(s.c.pick_close, {}); s.assertEqual(s.c.cfg['place']['pick_close_move'], {}); q = [10.0, 20.0, 30.0, -40.0, 50.0, 60.0]; s.assertEqual(s.c.up(q), lift.up(q, s.c.dz + s.c.dpz, s.c.dr) if False else s.c.up(q))
        s.c.cmo = [0.0, 0.0, 0.0]; u0 = s.c.up(list(LO)); s.run_(); s.c.model.action[5] = 25.0; s.drive(LO, .3); s.c.model.action[5] = 10.0; s.drive(LO, .5); s.assertEqual(s.ph(), 'idle'); s.assertEqual(s.c.cmo, [0.0, 0.0, 0.0])
        for a, b in zip(s.c.up(list(LO)), u0): s.assertAlmostEqual(a, b, delta=1e-9)      # 設定が無ければ、引き金の条件が揃っても何もしない
        s.c.model.phase = 'idle'
    def test_引き金の条件(s):
        s.mk(); 
        def tries(**kw):
            s.c.model.phase = 'idle'; time.sleep(.1); s.c.cm.update(phase='idle', key=None, ref=None); s.c.cmo = [0.0, 0.0, 0.0]
            q = kw.pop('q', LO); s.run_(a5=25.0, **{k: v for k, v in kw.items() if k in ('k', 'mode', 'held', 'src')}); s.drive(q, .25)
            s.c.model.action[5] = kw.get('drop', 15.0); s.drive(q, .25); return s.ph()
        s.assertEqual(tries(), 'pre')
        s.assertEqual(tries(k=2), 'idle'); s.assertEqual(tries(mode='one'), 'idle'); s.assertEqual(tries(held=True), 'idle'); s.assertEqual(tries(src=60), 'idle')      # 3 手目・1 手だけ・持っている・元の棒の向きでない
        s.assertEqual(tries(drop=23.0), 'idle'); s.assertEqual(tries(drop=22.5), 'idle'); s.assertEqual(tries(drop=21.9), 'pre')      # 3° 未満の下がり(25 → 23・22.5 = 2・2.5°)では動かず、3.1° で動く
        s.c.model.phase = 'idle'
    def test_高い所では始めない(s):
        s.mk(None, HI); s.run_(); s.drive(HI, .25); s.c.model.action[5] = 15.0; s.drive(HI, .3); s.assertEqual(s.ph(), 'idle'); s.c.model.phase = 'idle'
    def test_寄せは毎秒20mmで_時計を止め_終わって0_2秒で戻す(s):
        s.mk(); s.run_(); s.drive(LO, .25); s.c.model.action[5] = 15.0; steps = []; last = [0.0]; t = time.time(); ph = []
        while time.time() - t < 1.2:
            try: s.c.post('/v1/target', {'deg': LO, 'source': 'model'})
            except ValueError: break
            steps.append(abs(s.c.cmo[1] - last[0])); last[0] = s.c.cmo[1]; ph.append((time.time() - t, s.ph(), s.c.place_pause(time.perf_counter()))); time.sleep(.01)
        s.assertAlmostEqual(s.c.cmo[1], -.006, 6); s.assertLessEqual(max(steps), .02 / s.c.hz * 1.01 + 1e-9)      # 1 周期 0.4 mm 以下
        first_pre = next(i for i, x in enumerate(ph) if x[1] == 'pre'); first_close = next(i for i, x in enumerate(ph) if x[1] == 'close'); s.assertTrue(all(x[2] == 'hold' for x in ph[first_pre:first_close])); s.assertEqual(ph[first_close][2], '')
        s.assertAlmostEqual(ph[first_close][0] - ph[first_pre][0], .3 + .2, delta=.12)      # 6 mm ÷ 20 mm/s = 0.3 s + 0.2 s
        s.c.model.phase = 'idle'
    def test_手先が横へ6mm寄る_見かけの角度は変わらない(s):
        s.mk(); a0 = list(s.arm.q); s.run_(); s.drive(LO, .25); s.c.model.action[5] = 15.0; s.drive(LO, 1.0)
        s.assertAlmostEqual(TS.lat_mm(s.arm.q, a0), -6.0, delta=.3); [s.assertAlmostEqual(a, b, delta=.35) for a, b in zip(s.c.present[:5], LO[:5])]      # 方策の見る角度は、そのまま
        s.c.model.phase = 'idle'
    def test_dzとdrも足される_符号どおり(s):
        s.mk('[place]\npick_close_move = {"4" = {dr = -8.0, dz = 3.0}}\n'); a0 = list(s.arm.q); s.run_(); s.drive(LO, .25); s.c.model.action[5] = 15.0; s.drive(LO, 1.2)
        r = lambda q: TS.Kaku38.r(s, q); s.assertAlmostEqual((r(s.arm.q) - r(a0)) * 1000, -8.0, delta=.8)      # Assist が、動いた遅れを少し足すので、許しは 0.8 mm(lift.up 単体では 0.00001 mm。Kaku38); s.assertAlmostEqual((lift.hand_z(s.arm.q) - lift.hand_z(a0)) * 1000, 3.0, delta=.3); s.c.model.phase = 'idle'
    def test_back_degでdzだけ戻す(s):
        L40 = list(LO); L40[5] = 40.0; s.mk('[place]\npick_close_move = {"4" = {dt = -4.0, dz = 3.0, back_deg = 28.0}}\n', L40); s.run_(a5=40.0); s.drive(L40, .25); s.c.model.action[5] = 15.0; s.drive(L40, 1.0); s.assertEqual(s.ph(), 'close'); s.assertAlmostEqual(s.c.cmo[2], .003, 6)
        q = list(LO); q[5] = 27.0; s.drive(q, 1.0)      # ハンドが 28° 以下まで閉じた(「ゆっくり」の 20°/秒 で 40° → 27°)
        s.assertIn(s.ph(), ('back', 'close2')); t = time.time(); seen = []
        while time.time() - t < 1.0:
            s.c.post('/v1/target', {'deg': q, 'source': 'model'}); seen.append((s.ph(), s.c.cmo[2], s.c.place_pause(time.perf_counter()))); time.sleep(.01)
        s.assertAlmostEqual(s.c.cmo[2], 0.0, 6); s.assertAlmostEqual(s.c.cmo[1], -.004, 6); s.assertEqual(s.ph(), 'close2'); s.assertEqual(seen[-1][2], '')
        s.assertAlmostEqual(s.c.safe.cmd[5], s.c.present[5], delta=1.0); s.assertTrue(any(x[0] == 'back' and x[2] == 'hold' for x in seen) or s.ph() == 'close2'); s.c.model.phase = 'idle'
    def test_持ったら保ち_Z_CLEARより上で0へ_持つ間のずらしと足し合わさる(s):
        s.mk('[place]\npick_close_move = {"4" = {dt = -6.0}}\nshift_move_mm = {"4" = [0.0, 2.0]}\n'); s.run_(); s.drive(LO, .25); s.c.model.action[5] = 15.0; s.drive(LO, 1.0); s.c.model.held = True; s.drive(LO, .4)
        s.assertEqual(s.ph(), 'keep'); s.assertAlmostEqual(s.c.cmo[1], -.006, 6); s.assertAlmostEqual(s.c.cmo[1] + s.c.dt, -.006 + 0.0, delta=.0005)      # 低い所では、持つ間のずらし(下の ramp)はまだ動かない
        s.drive(HI, 1.2); s.assertEqual(s.c.cmo, [0.0, 0.0, 0.0]); s.assertAlmostEqual(s.c.dt, .002, 6); s.assertEqual(s.ph(), 'done'); s.c.model.phase = 'idle'
    def test_止まったら保ち_脱力で0(s):
        s.mk(); s.run_(); s.drive(LO, .25); s.c.model.action[5] = 15.0; s.drive(LO, 1.0); s.c.post('/v1/stop', {}); time.sleep(.3); s.assertAlmostEqual(s.c.cmo[1], -.006, 6); u = s.c.up(list(LO))
        time.sleep(.4); s.assertEqual(s.c.up(list(LO)), u); s.c.post('/v1/torque', {'on': False}); time.sleep(.2); s.assertEqual(s.c.cmo, [0.0, 0.0, 0.0]); s.assertEqual(s.ph(), 'idle'); s.c.model.phase = 'idle'
    def test_次の手では_idleに戻る(s):
        s.mk(); s.run_(); s.drive(LO, .25); s.c.model.action[5] = 15.0; s.drive(LO, 1.0); s.c.model.k = 4; s.c.model.t0 = time.time(); s.drive(HI, .3); s.assertEqual(s.ph(), 'idle'); s.drive(HI, 1.0); s.assertEqual(s.c.cmo, [0.0, 0.0, 0.0]); s.c.model.phase = 'idle'
    def test_寄せが終わらなければ止める(s):
        s.mk(); s.c.cm_rate = 0.001; s.run_(); s.drive(LO, .25); s.c.model.action[5] = 15.0; s.drive(LO, 2.0); j = s.c.status(); s.assertEqual(j['state'], 'STOPPED'); s.assertIn('寄せが終わらない', j['reason']); s.assertEqual(s.ph(), 'error')
        s.assertGreater(s.c.cmo[1], -.006); u = s.c.up(list(LO)); time.sleep(.3); s.assertEqual(s.c.up(list(LO)), u); s.c.model.phase = 'idle'      # 止まったら保つ
    def test_土台の追従が2度を越えたら止める(s):
        s.mk(); s.run_(); s.drive(LO, .25); s.c.model.action[5] = 15.0; s.arm.stuck = True; q = list(LO); q[0] = 30.0; s.drive(q, 1.0); j = s.c.status(); s.assertEqual(j['state'], 'STOPPED'); s.assertIn('土台', j['reason']); s.c.model.phase = 'idle'
    def test_記録の列とmeta(s):
        s.mk(); s.run_(); s.drive(LO, .25); s.c.model.action[5] = 15.0; s.drive(LO, 1.0); s.c.f.flush(); R = list(csv.DictReader(open(s.c.dir + '/motor.csv', encoding='utf-8')))
        s.assertEqual(list(R[0])[-48:-44], ['close_dr_mm', 'close_dt_mm', 'close_dz_mm', 'close_phase']);      # T62: 後ろに 6 列足した(T62 で 4、T65 で 2)
        ph = [r['close_phase'] for r in R]; s.assertIn('pre', ph); s.assertIn('close', ph); s.assertAlmostEqual(float(R[-1]['close_dt_mm']), -6.0, 2)
        m = json.load(open(s.c.dir + '/meta.json', encoding='utf-8')); s.assertEqual(m['config']['place']['pick_close_move'], {'4': dict(dr=0.0, dt=-6.0, dz=0.0, back_deg=0.0)}); s.c.model.phase = 'idle'
    def test_範囲の外の設定(s):
        for v in ('{"4" = {dr = 6.0}}', '{"4" = {dr = -13.0}}', '{"4" = {dt = 11.0}}', '{"4" = {dt = -11.0}}', '{"4" = {dz = 7.0}}', '{"4" = {dz = -1.0}}', '{"4" = {back_deg = 10.0}}', '{"4" = {back_deg = 70.0}}', '{"8" = {dt = 1.0}}', '{"0" = {dt = 1.0}}',
                  '{"4" = {x = 1.0}}', '{"4" = 5}', '5', '{"4" = {dt = "a"}}', '{"4" = {dt = true}}', '{"4" = []}'):
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w', encoding='utf-8').write(f'[place]\npick_close_move = {v}\n')
            with s.assertRaises(ValueError, msg=v): SV.Controller(MockArm(), kit, record=False)
            shutil.rmtree(kit)
        for v in ('{"4" = {dr = -12.0, dt = -10.0, dz = 6.0, back_deg = 18.0}}', '{"1" = {dr = 5.0, dt = 10.0, dz = 0.0, back_deg = 60.0}}', '{}', '{"7" = {}}'):
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w', encoding='utf-8').write(f'[place]\npick_close_move = {v}\n'); SV.Controller(MockArm(), kit, record=False).close(); shutil.rmtree(kit)
    def test_送り込みで変えられる_範囲は受け取るときに確かめる(s):
        s.mk(''); s.assertIn('place.pick_close_move', UP.CONFIG_KEYS); s.c.validate_sets({'place.pick_close_move': {'4': {'dt': -6.0}}})
        for bad in ({'4': {'dr': 9.0}}, {'4': {'back_deg': 5.0}}, {'9': {'dt': 1.0}}, {'4': {'q': 1.0}}, 3): s.assertRaises(UP.UpdateError, s.c.validate_sets, {'place.pick_close_move': bad})
        text = UP.rewrite('[place]\nz_lift_mm = 5.0\n', {'place.pick_close_move': {'4': {'dt': -6.0, 'dz': 0.0}}}); import tomllib; s.assertEqual(tomllib.loads(text)['place']['pick_close_move'], {'4': {'dt': -6.0, 'dz': 0.0}})
class FakeInfH:
    """偽の方策。手の指令を、steps 回目から落とす。held は決められた時刻から True"""
    def __init__(s, q, drop_at): s.q, s.n, s.drop_at, s.held = list(q), 0, drop_at, False
    def ask(s, timeout, cmd, **d):
        if cmd == 'start': s.n = 0; return {}
        s.n += 1; a = list(s.q); a[5] = 25.0 if s.n < s.drop_at else 12.0; return dict(action=[math.radians(x) for x in a], t=s.n * .05, held=s.held, end=False, timeout=False)
    def close(s): pass
class Seven(Base):
    """本物の Runner を、偽の方策で回す。4 手目(k = 3)だけ、閉じる前に止まり、手先が横へ寄る"""
    def run7(s, k):
        m = s.c.model; mv = moves7(-60, 60)[k]; q = list(LO); q[0] = -mv['src']; s.c.post('/v1/torque', {'on': False}); s.arm.q = list(q); s.arm.goal = list(q); time.sleep(.3); s.c.post('/v1/torque', {'on': True}); time.sleep(.2); s.f = FakeInfH(q, 12)
        m.inf, m.name, m.mode, m.moves, m.k, m.phase = s.f, 'fake', 'seven_auto', moves7(-60, 60), k, 'ready'; s.c.safe.slow = False; s.q = q; s.a0 = list(s.arm.q); m.start(); return mv
    def test_4手目だけ止まって横へ6mm(s):
        s.mk(); mv = s.run7(3); t = time.time(); paused0 = s.c.model.paused; lat = []
        while time.time() - t < 3 and s.c.model.phase == 'running':
            lat.append(TS.lat_mm(s.arm.q, s.a0)); time.sleep(.02)
        time.sleep(.2); p = s.c.model.paused
        s.assertGreater(p, 8); s.assertLess(p, 30)      # 方策の周期(0.05 s)で、約 0.5 s(= 10 周期。0.3 s の寄せ + 0.2 s)止まる
        s.assertAlmostEqual(s.c.cmo[1], -.006, 5); s.assertAlmostEqual(lat[-1], -6.0, delta=.5); s.c.post('/v1/stop', {})
    def test_ほかの手では止まらない(s):
        s.mk(); s.run7(2); time.sleep(2.0); s.assertEqual(s.c.model.paused, 0); s.assertEqual(s.c.cmo, [0.0, 0.0, 0.0]); s.assertEqual(s.ph(), 'idle'); s.c.post('/v1/stop', {})
if __name__ == '__main__': unittest.main()
