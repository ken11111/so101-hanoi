"""(T62)つかみ直し(regrasp_g_th_deg・regrasp_max)と、置く間の握りの変わりで止める(place_grip_jump_deg)。
python server/test_regrasp.py   模擬の腕(握るとコマで止まる)・偽の方策。記録 docs/サブエージェント/進み/T62_結果.md"""
import csv, json, math, os, shutil, sys, tempfile, time, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import server as SV, lift, updater as UP; from mock_arm import MockArm; from model import moves7
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LO = [0.0, 0.6, 42.6, -38.2, 92.9, 60.0]      # 手先 0.135 m(Z_CLEAR 0.182 より下)
class GripArm(MockArm):
    """ハンドが、コマに当たって block° より閉じない模擬の腕。after があれば、block + 10° より開いたあと、握りが after° に変わる(つかみ直しでよくなった形)"""
    def __init__(s, *a, block=None, after=None, **k): super().__init__(*a, **k); s.block, s.after, s.hit = block, after, False
    def read(s, now):
        super().read(now)
        if s.block is not None and s.q[5] <= s.block: s.q[5] = s.block; s.hit = True      # コマに当たった
        if s.after is not None and s.hit and s.q[5] > s.block + 10: s.block, s.after = s.after, None
        return list(s.q)
class FakeInfG:
    """偽の方策。腕は q のまま。手の指令は、drop 回目から −9°(閉じる)。held は drop + 3 回目から True"""
    def __init__(s, q, drop=6): s.q, s.n, s.drop = list(q), 0, drop
    def ask(s, timeout, cmd, **d):
        if cmd == 'start': s.n = 0; return {}
        s.n += 1; a = list(s.q); a[5] = 60.0 if s.n < s.drop else -9.0
        return dict(action=[math.radians(x) for x in a], t=s.n * .05, held=s.n >= s.drop + 3, end=False, timeout=False)
    def close(s): pass
def kit_with(local):
    kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(ROOT + '/config/common.toml', kit + '/config/')
    
    with open(kit + '/config/local.toml', 'w', encoding='utf-8') as f: f.write(local)
    return kit
class Flow(unittest.TestCase):
    """本物の Runner を偽の方策で回す。2 手目(中、−60° → 0°)を、元の棒の所(手先は下)で閉じる"""
    CFG = '[place]\nregrasp_g_th_deg = {"2" = 9.0, "7" = 4.5}\n'
    def mk(s, local=None, block=11.0, after=None, k=1, record=True):
        s.kit = kit_with(s.CFG if local is None else local); mv = moves7(-60, 60)[k]; q = list(LO); q[0] = -mv['src']
        s.arm = GripArm(start=q, block=block, after=after); s.c = SV.Controller(s.arm, s.kit, record=record); time.sleep(.2); s.c.post('/v1/torque', {'on': True}); time.sleep(.2)
        m = s.c.model; m.inf, m.name, m.mode, m.moves, m.k, m.phase = FakeInfG(q), 'fake', 'seven_auto', moves7(-60, 60), k, 'ready'; s.c.safe.slow = False; s.a0 = list(s.arm.q); m.start()
    def tearDown(s):
        if hasattr(s, 'c'):
            try: s.c.post('/v1/stop', {})
            except Exception: pass
            s.c.close()
        shutil.rmtree(getattr(s, 'kit', '/nonexistent'), ignore_errors=True)
    def watch(s, sec, until=None):
        t = time.time(); ph = []; arm = 0.0; gmax = 0.0
        while time.time() - t < sec:
            with s.c.lock: ph.append(s.c.rg['phase']); arm = max(arm, max(abs(a - b) for a, b in zip(s.arm.q[:5], s.a0[:5]))); gmax = max(gmax, s.arm.q[5]) if s.c.rg['phase'] != 'idle' else gmax
            if until and until(): break
            time.sleep(.02)
        return ph, arm, gmax
    def test_握りが大きいと_開いて閉じ直し_よくなれば続ける(s):
        s.mk(after=6.5); ph, arm, gmax = s.watch(8, lambda: s.c.rg['phase'] in ('ok', 'error'))
        time.sleep(.5); rg = s.c.rg
        s.assertEqual(rg['phase'], 'ok', s.c.safe.reason); s.assertEqual(rg['n'], 1); s.assertAlmostEqual(rg['g'], 6.5, delta=.3)
        s.assertIn('open', ph); s.assertIn('close', ph); s.assertEqual(s.c.safe.state, 'MOVING'); s.assertEqual(s.c.model.phase, 'running')
        s.assertLess(arm, .5)      # 腕の 5 関節は動かない(手を上げない・横へ動かさない)
        s.assertGreater(gmax, 11.0 + 10); s.assertLessEqual(gmax, SV.RG_OPEN_MAX + .1)      # 11 + 15 = 26° まで開く(上限 45°)
        s.assertGreater(s.c.model.paused, 20)      # 開いて閉じ直す間(約 2 秒)、方策の時計は止まる
        s.c.f.flush(); R = list(csv.DictReader(open(s.c.dir + '/motor.csv', encoding='utf-8')))
        s.assertEqual(list(R[0])[-44:-40], ['regrasp_phase', 'regrasp_n', 'regrasp_g_deg', 'place_grip_d_deg']); P = {r['regrasp_phase'] for r in R}; s.assertTrue({'idle', 'open', 'close', 'ok'} <= P, P)
        s.assertEqual(R[-1]['regrasp_n'], '1'); s.assertAlmostEqual(float(R[-1]['regrasp_g_deg']), 6.5, delta=.3)
        m = json.load(open(s.c.dir + '/meta.json', encoding='utf-8'))['config']['place']; s.assertEqual((m['regrasp_g_th_deg'], m['regrasp_max'], m['place_grip_jump_deg']), ({'2': 9.0, '7': 4.5}, 1, 0.0)); s.assertEqual((m['regrasp_lift_mm'], m['regrasp_shift_mm']), (3.0, []))      # T65: 既定はずらさない
        s.assertEqual(list(R[0])[-40:-38], ['regrasp_dr_mm', 'regrasp_dt_mm']); s.assertTrue(all(float(r['regrasp_dr_mm']) == 0 and float(r['regrasp_dt_mm']) == 0 for r in R if r['regrasp_dr_mm'] is not None)); s.assertNotIn('rise', P)
    def test_閉じ直しても大きいと止まる(s):
        s.mk(); ph, arm, _ = s.watch(8, lambda: s.c.rg['phase'] in ('ok', 'error'))
        time.sleep(.3); s.assertEqual(s.c.rg['phase'], 'error'); s.assertEqual(s.c.safe.state, 'STOPPED'); s.assertIn('つかみ直しても', s.c.safe.reason); s.assertIn('2 手目', s.c.safe.reason)
        s.assertEqual(s.c.rg['n'], 1); s.assertIn('open', ph); s.assertLess(arm, .5)
    def test_上限0なら開かずに止まる(s):
        s.mk('[place]\nregrasp_g_th_deg = {"2" = 9.0}\nregrasp_max = 0\n'); ph, _, _ = s.watch(6, lambda: s.c.rg['phase'] in ('ok', 'error'))
        time.sleep(.3); s.assertEqual(s.c.safe.state, 'STOPPED'); s.assertIn('上限 0', s.c.safe.reason); s.assertNotIn('open', ph)
    def test_ずらしの流れ_開く_上げる_ずらす_下ろす_閉じ直す_記録(s):
        s.mk('[place]\nregrasp_g_th_deg = {"2" = 9.0}\nregrasp_max = 2\nregrasp_lift_mm = 4.0\nregrasp_shift_mm = [[2, 0], [2, 2]]\n', after=6.5)
        zmax = 0.0; ph = []; z0 = None; t = time.time()
        while time.time() - t < 10:
            with s.c.lock:
                ph.append(s.c.rg['phase']); o = list(s.c.cmo); zmax = max(zmax, o[2])
                if s.c.rg['phase'] in ('ok', 'error'): break
            time.sleep(.02)
        time.sleep(.5); rg = s.c.rg
        s.assertEqual(rg['phase'], 'ok', s.c.safe.reason); s.assertEqual(rg['n'], 1)      # 1 回目(2, 0)で握りがよくなった
        i = [ph.index(x) for x in ('open', 'rise', 'lower', 'close')]; s.assertEqual(i, sorted(i))
        s.assertAlmostEqual(zmax, .004, delta=1e-4)      # 4 mm 上げた
        s.assertAlmostEqual(s.c.cmo[0], .002, delta=1e-6); s.assertAlmostEqual(s.c.cmo[1], 0, delta=1e-6); s.assertAlmostEqual(s.c.cmo[2], 0, delta=1e-6)      # ずらしたまま、高さは元
        s.assertEqual((rg['dr'], rg['dt']), (2.0, 0.0))
        s.c.f.flush(); R = list(csv.DictReader(open(s.c.dir + '/motor.csv', encoding='utf-8')))
        s.assertEqual((lambda Q: (float(Q['regrasp_dr_mm']), float(Q['regrasp_dt_mm'])))([r for r in R if r['regrasp_dt_mm'] is not None][-1]), (2.0, 0.0)); s.assertIn('rise', {r['regrasp_phase'] for r in R})
        m = json.load(open(s.c.dir + '/meta.json', encoding='utf-8'))['config']['place']; s.assertEqual((m['regrasp_lift_mm'], m['regrasp_shift_mm']), (4.0, [[2.0, 0.0], [2.0, 2.0]]))
    def test_ずらしが腕へ送る角度に届く(s):      # (T67)open〜lower の間(方策の時計は止まる)に、腕へ書いた角度(arm.goal)の手先が、指令(safe.cmd)より regrasp_lift_mm 上がる
        s.mk('[place]\nregrasp_g_th_deg = {"2" = 9.0}\nregrasp_max = 2\nregrasp_lift_mm = 4.0\nregrasp_shift_mm = [[2, 0]]\n', after=6.5)
        dz = []; t = time.time()
        while time.time() - t < 10:
            with s.c.lock:
                if s.c.rg['phase'] in ('ok', 'error'): break
                if s.c.rg['phase'] in ('rise', 'lower'): dz.append((lift.hand_z(s.arm.goal) - lift.hand_z(s.c.safe.cmd)) * 1000)
            time.sleep(.02)
        s.assertEqual(s.c.rg['phase'], 'ok', s.c.safe.reason); s.assertAlmostEqual(max(dz), 4.0, delta=.3)
    def test_2回目は足し算でずらす(s):
        s.mk('[place]\nregrasp_g_th_deg = {"2" = 9.0}\nregrasp_max = 3\nregrasp_shift_mm = [[2, 0], [2, 2]]\n')      # 閉じ直しても大きい
        t = time.time()
        while time.time() - t < 12 and s.c.rg['phase'] != 'error': time.sleep(.02)
        s.assertEqual(s.c.rg['phase'], 'error'); s.assertEqual(s.c.rg['n'], 3); s.assertEqual((s.c.rg['dr'], s.c.rg['dt']), (4.0, 2.0)); s.assertIn('つかみ直しても', s.c.safe.reason)
    def test_握りが閾値以下なら何もしない(s):
        s.mk(block=6.5); ph, _, _ = s.watch(6, lambda: s.c.rg['phase'] in ('ok', 'error'))
        time.sleep(.3); s.assertEqual(s.c.rg['phase'], 'ok'); s.assertEqual(s.c.rg['n'], 0); s.assertNotIn('open', ph); s.assertEqual(s.c.safe.state, 'MOVING'); s.assertEqual(s.c.model.paused, 0)
    def test_設定が空なら今と同じ(s):
        s.mk('', record=False); ph, _, _ = s.watch(3); s.assertEqual(set(ph), {'idle'}); s.assertEqual(s.c.safe.state, 'MOVING'); s.assertEqual(s.c.model.paused, 0)
        s.assertEqual((s.c.cfg['place']['regrasp_g_th_deg'], s.c.cfg['place']['regrasp_max'], s.c.cfg['place']['place_grip_jump_deg']), ({}, 1, 0.0))
    def test_ほかの手ではしない(s):
        s.mk(k=2, record=False); ph, _, _ = s.watch(3); s.assertEqual(set(ph), {'idle'}); s.assertEqual(s.c.safe.state, 'MOVING')
class Jump(unittest.TestCase):
    """置く間の握りの変わり。置く間の形(手先は下、行き先 0° の棒の向き)を作り、指令を送り続ける(test_server.Place と同じやり方)"""
    LO = [0.0, 0.6, 42.6, -38.2, 92.9, -9.0]
    def mk(s, local):
        s.kit = kit_with(local); s.arm = GripArm(start=s.LO[:5] + [10.0], block=10.0); s.c = SV.Controller(s.arm, s.kit, record=False); time.sleep(.2); s.c.post('/v1/torque', {'on': True}); time.sleep(.1)
        m = s.c.model; m.moves = [dict(piece='ring_m', src=60, dst=0, src_level=0, dst_level=0)] * 7; m.k, m.mode, m.t0, m.phase, m.held = 1, 'seven_auto', time.time(), 'running', True
        s.c.pl = dict(key=(m.t0, 1), checked=True, entered=False, hold_end=0.0, place=False)
    def tearDown(s): s.c.model.phase = 'idle'; s.c.close(); shutil.rmtree(s.kit)
    def drive(s, q, sec):
        t = time.time()
        while time.time() - t < sec:
            try: s.c.post('/v1/target', {'deg': q, 'source': 'model'})
            except ValueError: return
            time.sleep(.02)
    def test_2度変わったら止めて上げる(s):
        s.mk('[place]\nplace_grip_jump_deg = 2.0\n'); z0 = lift.hand_z(s.arm.q); s.drive(s.LO, .4); s.assertEqual(s.c.safe.state, 'MOVING'); s.assertTrue(s.c.pl['place']); s.assertAlmostEqual(s.c.pl['g0'], 10.0, delta=.1)
        s.arm.block = 8.5; s.drive(s.LO, .4); s.assertEqual(s.c.safe.state, 'MOVING')      # 1.5° は止めない
        s.arm.block = 7.0; s.drive(s.LO, .4); s.assertEqual(s.c.safe.state, 'STOPPED'); s.assertIn('握りの変わり', s.c.safe.reason); s.assertIn('置く間の当たり', s.c.safe.reason)
        time.sleep(2.5); s.assertIsNone(s.c.safe.backoff); s.assertAlmostEqual((lift.hand_z(s.arm.q) - z0) * 1000, s.c.safe.cfg.place_backoff_mm, delta=1.5)      # 当たりと同じに持ち上げる
    def test_放し始めでは見ない(s):
        s.mk('[place]\nplace_grip_jump_deg = 2.0\n'); s.drive(s.LO, .4); q = list(s.LO); q[5] = 30.0; s.drive(q, 2.0)
        s.assertGreater(s.arm.q[5], 25); s.assertEqual(s.c.safe.state, 'MOVING')
    def test_0なら見ない(s):
        s.mk(''); s.drive(s.LO, .4); s.arm.block = 4.0; s.drive(s.LO, .4); s.assertEqual(s.c.safe.state, 'MOVING'); s.assertAlmostEqual(s.c.pgd, -6.0, delta=.2)      # 記録の列には出る
class Cfg(unittest.TestCase):
    def test_範囲の外は起動できない(s):
        for v in ('regrasp_g_th_deg = {"2" = 0.4}', 'regrasp_g_th_deg = {"2" = 41.0}', 'regrasp_g_th_deg = {"8" = 9.0}', 'regrasp_g_th_deg = {"0" = 9.0}', 'regrasp_g_th_deg = {"2" = "a"}', 'regrasp_g_th_deg = {"2" = true}', 'regrasp_g_th_deg = 9.0',
                  'regrasp_max = -1', 'regrasp_lift_mm = -1.0', 'regrasp_lift_mm = 10.5', 'regrasp_lift_mm = true', 'regrasp_shift_mm = [[5.1, 0]]', 'regrasp_shift_mm = [[0, -5.1]]', 'regrasp_shift_mm = [[5, 0], [4, 0]]', 'regrasp_shift_mm = [[0, 5], [0, 5]]', 'regrasp_shift_mm = [[1, 1], [1, 1], [1, 1], [1, 1]]', 'regrasp_shift_mm = [[1]]', 'regrasp_shift_mm = [1, 2]', 'regrasp_shift_mm = 2', 'regrasp_shift_mm = [[true, 0]]', 'regrasp_max = 4', 'regrasp_max = 1.0', 'regrasp_max = true', 'place_grip_jump_deg = 0.4', 'place_grip_jump_deg = 21.0', 'place_grip_jump_deg = -1.0', 'place_grip_jump_deg = "2"', 'place_grip_jump_deg = nan'):
            kit = kit_with(f'[place]\n{v}\n')
            with s.assertRaises(ValueError, msg=v): SV.Controller(MockArm(), kit, record=False)
            shutil.rmtree(kit)
        for v in ('regrasp_g_th_deg = {"2" = 9.0, "7" = 4.5}', 'regrasp_g_th_deg = {"1" = 0.5, "7" = 40}', 'regrasp_max = 0', 'regrasp_lift_mm = 0', 'regrasp_lift_mm = 10', 'regrasp_shift_mm = []', 'regrasp_shift_mm = [[2, 0], [2, 2], [2, -2]]', 'regrasp_shift_mm = [[5, -5], [3, 5]]', 'regrasp_max = 3', 'place_grip_jump_deg = 0', 'place_grip_jump_deg = 0.5', 'place_grip_jump_deg = 20.0'):
            kit = kit_with(f'[place]\n{v}\n'); SV.Controller(MockArm(), kit, record=False).close(); shutil.rmtree(kit)
    def test_送り込みで変えられる_範囲は受け取るときに確かめる(s):
        for k in ('place.regrasp_g_th_deg', 'place.regrasp_max', 'place.place_grip_jump_deg', 'place.regrasp_lift_mm', 'place.regrasp_shift_mm'): s.assertIn(k, UP.CONFIG_KEYS)
        kit = kit_with(''); c = SV.Controller(MockArm(), kit, record=False)
        try:
            c.validate_sets({'place.regrasp_g_th_deg': {'2': 9.0, '7': 4.5}, 'place.regrasp_max': 1, 'place.place_grip_jump_deg': 2.0, 'place.regrasp_lift_mm': 3, 'place.regrasp_shift_mm': [[2, 0], [2, 2]]})
            for k, bad in (('place.regrasp_g_th_deg', {'2': 50.0}), ('place.regrasp_g_th_deg', {'9': 5.0}), ('place.regrasp_max', 5), ('place.regrasp_lift_mm', 11), ('place.regrasp_shift_mm', [[6, 0]]), ('place.place_grip_jump_deg', 0.1)): s.assertRaises(UP.UpdateError, c.validate_sets, {k: bad})
            import tomllib; text = UP.rewrite('[place]\nz_lift_mm = 5.0\n', {'place.regrasp_g_th_deg': {'2': 9.0, '7': 4.5}, 'place.place_grip_jump_deg': 2.0}); d = tomllib.loads(text)['place']
            s.assertEqual((d['regrasp_g_th_deg'], d['place_grip_jump_deg']), ({'2': 9.0, '7': 4.5}, 2.0))
        finally: c.close(); shutil.rmtree(kit)
if __name__ == '__main__': unittest.main()
