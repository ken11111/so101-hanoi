"""(T100)試し A(hover_probe): 置く間の待つ間(待つ間の補正のあと)に、cmo の奥行きを hover_probe_dr_mm の順に動かして止め、画像の e・dep・θ の中央値を残し、元へ戻してから下ろす。
python server/test_hover_probe.py   模擬の腕。画像の値は wlog へ入れる(test_hover_cam と同じ)。記録 docs/サブエージェント/進み/T100_結果.md"""
import csv, os, shutil, sys, tempfile, time, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import server as SV; import test_server as TS; import test_hover_cam as THC
ON = 'hover_probe = true\nhover_probe_k = [1]\nhover_probe_hold_s = 0.5\nhover_probe_dr_mm = [0.0, -3.0, -6.0, 0.0]\n'      # (T108)設定の段([0, −2, −4, −6, 0])に依らず、この試験は 4 段で
def live(c): return (13.8, 12.0 - 0.96 * c.cmo[0] * 1000, 20.0)      # 横 e は基準どおり(Δ 0)、奥行き dep は dr + 1 mm で −0.96(模擬)、傾き 20°
class Probe(unittest.TestCase):
    LO = TS.Place.LO; mk = TS.Place.mk; run_ = TS.Place.run_; drive = TS.Place.drive; start = THC.Hover.start
    def tearDown(s): s.stop_f = True; TS.Place.tearDown(s)
    def watch(s, sec, until=None):
        out = []; t = time.time(); c = s.c
        while time.time() - t < sec:
            s.drive(s.lo, .05); out.append((c.pb['phase'], c.cmo[0] * 1000, c.place_pause(time.perf_counter()), c.safe.state, c.hv['phase'], c._pb_cols()))
            if until and until(out[-1]): break
        return out
    def go(s, cfg=ON, lv=live, sec=12.0):
        c = s.start(cfg=THC.CFG + cfg, live=lv); d = tempfile.mkdtemp(); c.dir = d; s.addCleanup(shutil.rmtree, d, True)
        return c, s.watch(sec, lambda r: r[0] in ('done', 'off'))
    def test_段ごとに止めて測り_元へ戻す(s):      # [0, −3, −6, 0] → dep 12・14.88・17.76・12
        c, o = s.go(); p = c.pb; s.assertEqual(p['phase'], 'done'); s.assertEqual([r['dr'] for r in p['res']], [0.0, -3.0, -6.0, 0.0])
        for r, want in zip(p['res'], (12.0, 12.0 + 2.88, 12.0 + 5.76, 12.0)): s.assertAlmostEqual(r['dep'], want, delta=.3); s.assertAlmostEqual(r['lat'], 13.8, delta=.01); s.assertAlmostEqual(r['tilt'], 20.0, delta=.01); s.assertGreaterEqual(r['n'], 3)
        s.assertAlmostEqual(c.cmo[0], 0.0, delta=1e-9); s.assertGreaterEqual(min(x[1] for x in o), -6.0 - 1e-6)      # 最後は元の位置。−6 mm より外へは出ない
        busy = [r for r in o if r[0] in SV.PB_BUSY]; s.assertTrue(busy); s.assertEqual({r[2] for r in busy}, {'hold'}); s.assertEqual({r[3] for r in busy}, {'MOVING'})
        s.assertTrue(all(r[4] in ('done', 'off') for r in busy))      # 待つ間の補正が終わってから
        s.assertEqual({r[5][0] for r in busy if r[0] == 'hold'}, {1, 2, 3, 4}); s.assertEqual({r[5][1] for r in busy if r[0] == 'hold'}, {0.0, -3.0, -6.0})
        ev = list(csv.reader(open(os.path.join(c.dir, 'events.csv'), encoding='utf-8'))); e = [r for r in ev if r[1] == '試し A']; s.assertEqual(len(e), 1); s.assertIn('dr -6.0 mm: 横 e +13.80 奥行き dep +17.7', e[0][2]); c.model.phase = 'idle'
    def test_段ごとに口のずれも残す(s):      # (T108)wlog の 6 つ目(上の口のずれ e_top)の中央値を、各段に「口」として events.csv に
        c, o = s.go(lv=lambda c: (13.8, 12.0 - 0.96 * c.cmo[0] * 1000, 20.0, 15.0 + 0.7 * c.cmo[0] * 1000)); p = c.pb; s.assertEqual(p['phase'], 'done')
        for r, want in zip(p['res'], (15.0, 15.0 - 2.1, 15.0 - 4.2, 15.0)): s.assertAlmostEqual(r['top'], want, delta=.3)
        ev = [r for r in csv.reader(open(os.path.join(c.dir, 'events.csv'), encoding='utf-8')) if r[1] == '試し A']; s.assertEqual(len(ev), 1); s.assertIn('傾き +20.00 口 +10.8', ev[0][2]); c.model.phase = 'idle'
    def test_口が無ければ線(s):
        c, o = s.go(); ev = [r for r in csv.reader(open(os.path.join(c.dir, 'events.csv'), encoding='utf-8')) if r[1] == '試し A']; s.assertIn('傾き +20.00 口 — n', ev[0][2]); c.model.phase = 'idle'
    def test_待つ間の補正でずらした位置が基準(s):      # 横 e = 23.8 → Δ +10 → dt 10.42 mm。試しは奥行きだけ動かし、横は保つ
        c, o = s.go(lv=lambda c: (23.8 - 0.96 * c.cmo[1] * 1000, 12.0 - 0.96 * c.cmo[0] * 1000, 20.0)); s.assertAlmostEqual(c.hv['dt'], 10.0 / 0.96, delta=.05)
        hold = [r for r in o if r[0] in SV.PB_BUSY]; s.assertTrue(hold); s.assertAlmostEqual(c.cmo[1] * 1000, 10.0 / 0.96, delta=.15); s.assertAlmostEqual(c.cmo[0], 0.0, delta=1e-9); c.model.phase = 'idle'
    def test_試しBの寄せのあとの位置が基準(s):
        c = s.start(cfg=THC.CFG + ON + 'grip_offset_corr = true\ngrip_offset_k = [1]\n', live=live); d = tempfile.mkdtemp(); c.dir = d; s.addCleanup(shutil.rmtree, d, True)
        c.go = dict(c._go0((c.model.t0, 0)), phase='done', D=-4.0); o = s.watch(12.0, lambda r: r[0] in ('done', 'off'))
        s.assertEqual(c.pb['phase'], 'done'); s.assertAlmostEqual(c.pb['b'][0] * 1000, -4.0, delta=.15); s.assertGreaterEqual(min(x[1] for x in o), -10.0 - 1e-3); s.assertAlmostEqual(c.cmo[0] * 1000, -4.0, delta=.15); c.model.phase = 'idle'
    def test_オフ_対象でない手は何もしない(s):
        c, o = s.go(cfg='', sec=4.0); s.assertEqual(c.pb['phase'], 'off'); s.assertAlmostEqual(c.cmo[0], 0.0, delta=1e-9); c.model.phase = 'idle'; c.close(); shutil.rmtree(s.kit); s.stop_f = True
        c, o = s.go(cfg='hover_probe = true\n', sec=4.0); s.assertEqual(c.pb['phase'], 'off'); c.model.phase = 'idle'      # 既定 [7](T103)、ここは 1 手目
    def test_置く間が終われば試しはやめる(s):
        c = s.start(cfg=THC.CFG + ON, live=live); c.dir = tempfile.mkdtemp(); s.addCleanup(shutil.rmtree, c.dir, True); s.watch(6.0, lambda r: r[0] == 'hold'); s.assertEqual(c.pb['phase'], 'hold')
        c._pb_end(); s.assertEqual(c.pb['phase'], 'done'); s.assertEqual(c._pb_cols(), (None, None)); c.model.phase = 'idle'
    def test_T104_途中で終わっても測れた段を残す(s):
        c = s.start(cfg=THC.CFG + ON, live=live); c.dir = tempfile.mkdtemp(); s.addCleanup(shutil.rmtree, c.dir, True); s.watch(8.0, lambda r: r[0] == 'hold' and r[5][0] == 3)
        s.assertEqual(len(c.pb['res']), 2); c._pb_end(); time.sleep(.2)
        e = [r for r in csv.reader(open(os.path.join(c.dir, 'events.csv'), encoding='utf-8')) if r[1] == '試し A']; s.assertEqual(len(e), 1); s.assertIn('dr -3.0 mm', e[0][2]); s.assertTrue(e[0][2].endswith('(途中で終わった)')); c.model.phase = 'idle'
    def test_T104_試しの間は手先が見かけの高さの線を越えても置く間のまま(s):      # 7 手目(143145)で dr −6 mm にすると手先が 3〜4 mm 上がり Z_CLEAR(182)を越え、置く間が終わって試しが切れた
        c = s.start(cfg=THC.CFG + ON, live=live); c.dir = tempfile.mkdtemp(); s.addCleanup(shutil.rmtree, c.dir, True); s.watch(8.0, lambda r: r[0] == 'hold' and r[5][0] == 2)
        zc = SV.lift.Z_CLEAR; s.addCleanup(setattr, SV.lift, 'Z_CLEAR', zc); SV.lift.Z_CLEAR = SV.lift.hand_z(c.present) - 0.003      # 今の手先より 3 mm 下へ(= 手先が線を越えた)
        o = s.watch(12.0, lambda r: r[0] in ('done', 'off')); s.assertEqual(c.pb['phase'], 'done'); s.assertEqual([r['dr'] for r in c.pb['res']], [0.0, -3.0, -6.0, 0.0])
        s.assertEqual({r[2] for r in o if r[0] in SV.PB_BUSY}, {'hold'}); SV.lift.Z_CLEAR = zc; c.model.phase = 'idle'
    def test_重ね描きの値(s):
        c = s.start(cfg=THC.CFG + ON, live=live); c.dir = tempfile.mkdtemp(); s.addCleanup(shutil.rmtree, c.dir, True); s.watch(6.0, lambda r: r[0] == 'hold' and r[5][0] == 2)
        v = c.cam_ov()['probe']; s.assertEqual((v['phase'], v['i'], v['n'], v['dr_mm']), ('hold', 1, 4, -3.0)); c.hover_probe = False; s.assertIsNone(c.cam_ov()['probe']); c.model.phase = 'idle'
class Cfg(unittest.TestCase):
    mk = TS.Place.mk
    def tearDown(s): TS.Place.tearDown(s)
    def test_既定はオフ_範囲(s):
        s.mk('', TS.Place.LO); c = s.c; pl = c.cfg['place']
        s.assertEqual((pl['hover_probe'], pl['hover_probe_k'], pl['hover_probe_dr_mm'], pl['hover_probe_hold_s']), (False, [7], [0.0, -2.0, -4.0, -6.0, 0.0], 2.0)); s.assertIs(c.status()['hover_probe'], False)      # (T108)設定の段を細かく
        s.assertEqual((c.top_k, c._place_meta()['cam_top_k']), ([7], [7]))      # (T108)上の口を測る手
        for k, v in (('hover_probe', '"yes"'), ('hover_probe_k', '[9]'), ('hover_probe_k', '[0]'), ('hover_probe_k', '[8]'), ('hover_probe_k', '[1.5]'), ('hover_probe_k', '[true]'), ('hover_probe_dr_mm', '[0.0, -9.0]'), ('hover_probe_dr_mm', '[]'), ('hover_probe_dr_mm', '[0, 1, 2, 3, 4, 5, 6]'), ('hover_probe_dr_mm', '[true]'), ('hover_probe_hold_s', '0.1'), ('hover_probe_hold_s', '6'), ('cam_top_k', '[8]'), ('cam_top_k', '[true]')):
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(TS.ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write(f'[place]\n{k} = {v}\n')
            with s.assertRaises(ValueError, msg=(k, v)) as cm: SV.Controller(TS.MockArm(), kit, record=False)
            s.assertIn(k, str(cm.exception)); shutil.rmtree(kit)
        for v in ('[1]', '[7]', '[1, 2, 3, 4, 5, 6, 7]', '[]'):      # (T103)手の番号は 1〜7 で通る
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(TS.ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write(f'[place]\nhover_probe_k = {v}\n')
            c2 = SV.Controller(TS.MockArm(), kit, record=False); s.assertEqual(c2.probe_k, eval(v), v); c2.close(); shutil.rmtree(kit)
    def test_画面のチェック_読み直しても保つ(s):
        s.mk('', TS.Place.LO); c = s.c
        c.post('/v1/hover_probe', {'on': True}); s.assertIs(c.hover_probe, True); s.assertIs(c.status()['hover_probe'], True)
        c.reload_local(); s.assertIs(c.hover_probe, True)
        c.post('/v1/hover_probe', {'on': False}); c.reload_local(); s.assertIs(c.hover_probe, False)
        with s.assertRaises(ValueError): c.post('/v1/hover_probe', {})
if __name__ == '__main__': unittest.main()
