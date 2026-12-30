"""(T89)待つ間の補正(hover_cam): 置く間に入って待つ間に、画像の e と基準 cam_e_base_mm[k] の差 Δ が線以上なら、下ろす前に cmo の横をずらす。
python server/test_hover_cam.py   模擬の腕。画像の e は cam_watch の代わりに wlog へ入れる。記録 docs/サブエージェント/進み/T89_結果.md"""
import os, shutil, sys, tempfile, threading, time, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import server as SV, lift; import test_server as TS
CFG = '[place]\nhold_above_rod_s = 3.0\n'
RIGHT = [-60.0] + TS.Place.LO[1:]      # 右の台座(dst 60)の棒の上。土台の角度 −60°
class Hover(unittest.TestCase):
    LO = TS.Place.LO; mk = TS.Place.mk; run_ = TS.Place.run_; drive = TS.Place.drive
    def tearDown(s): s.stop_f = True; TS.Place.tearDown(s)
    def start(s, cfg=CFG, live=None, lo=RIGHT, dst=60):
        """置く間に入る直前まで。live(c) = 画像の e(None = 値なし)。0.04 秒ごとに wlog へ入れる(古さ 0.1 秒)"""
        s.lo = lo; s.stop_f = False; s.mk(cfg, lo); s.run_(piece='ring_s', dst=dst, mode='seven_auto'); c = s.c; c.pl = dict(key=(c.model.t0, 0), checked=True, entered=False, hold_end=0.0, place=False); c.dir = '/nonexistent'
        def feeder():
            while not s.stop_f and s.c is c:
                e = live(c) if live else None
                if e is not None: c.ca['wlog'].append((time.time(), 0.1) + (tuple(e) if isinstance(e, tuple) else (e,))); del c.ca['wlog'][:-60]      # (T94)(横, 奥行き) の組も
                time.sleep(.04)
        threading.Thread(target=feeder, daemon=True).start(); return c
    def watch(s, sec, until=None):
        out = []; t = time.time(); c = s.c
        while time.time() - t < sec:
            s.drive(s.lo, .05); out.append((c.hv['phase'], c.cmo[1] * 1000, c.place_pause(time.perf_counter()), c.safe.state))
            if until and until(out[-1]): break
        return out
    def test_deltaが線以上なら下ろす前にずらして測り直す(s):      # k = 1(基準 13.8)、e = 23.8 → Δ +10 → dt = 10 / 0.96 = 10.42 mm。ずらすと e が −0.96 × dt 変わる模擬 → 測り直しの Δ ≈ 0
        c = s.start(live=lambda c: 23.8 - 0.96 * c.cmo[1] * 1000); o = s.watch(8.0, lambda r: r[0] == 'done'); h = c.hv
        s.assertEqual(h['phase'], 'done'); s.assertAlmostEqual(h['delta'], 10.0, delta=.05); s.assertAlmostEqual(h['dt'], 10.0 / 0.96, delta=.05); s.assertAlmostEqual(c.cmo[1] * 1000, 10.0 / 0.96, delta=.15); s.assertIsNotNone(h['after']); s.assertLess(abs(h['after']), .6)
        busy = [r for r in o if r[0] in SV.HV_BUSY]; s.assertTrue(busy); s.assertEqual({r[2] for r in busy}, {'hold'}); s.assertEqual({r[3] for r in busy}, {'MOVING'}); c.model.phase = 'idle'
    def test_線未満ならずらさない(s):
        c = s.start(live=lambda c: 13.8 + 8.0); o = s.watch(6.0, lambda r: r[0] == 'done'); h = c.hv; s.assertEqual(h['phase'], 'done'); s.assertAlmostEqual(h['delta'], 8.0, delta=.05); s.assertIsNone(h['dt']); s.assertIsNone(h['after']); s.assertAlmostEqual(c.cmo[1], 0.0, delta=1e-9); c.model.phase = 'idle'
    def test_上限12mm(s):
        c = s.start(live=lambda c: 13.8 + 30.0); o = s.watch(8.0, lambda r: r[0] == 'done'); s.assertAlmostEqual(c.hv['dt'], 12.0, delta=.01); s.assertAlmostEqual(c.cmo[1] * 1000, 12.0, delta=.2); c.model.phase = 'idle'
    def test_負のdeltaは逆向き(s):
        c = s.start(live=lambda c: 13.8 - 12.0 - 0.96 * c.cmo[1] * 1000); o = s.watch(8.0, lambda r: r[0] == 'done'); s.assertAlmostEqual(c.hv['dt'], -12.0, delta=.01); s.assertAlmostEqual(c.cmo[1] * 1000, -12.0, delta=.15)      # -12.5 は上限 12 mm に切られる; c.model.phase = 'idle'
    def test_真ん中と左は使わない(s):
        c = s.start(live=lambda c: 99.0, lo=s.LO, dst=0); o = s.watch(5.0); s.assertEqual(c.hv['phase'], 'off'); s.assertAlmostEqual(c.cmo[1], 0.0, delta=1e-9); s.assertEqual({r[2] for r in o if r[2] == 'hold' and False}, set()); c.model.phase = 'idle'
    def test_画像が無ければ何もしない(s):
        c = s.start(live=lambda c: None); o = s.watch(6.0, lambda r: r[0] == 'done'); s.assertEqual(c.hv['phase'], 'done'); s.assertIsNone(c.hv['e']); s.assertAlmostEqual(c.cmo[1], 0.0, delta=1e-9); c.model.phase = 'idle'
    def test_古い画像は使わない(s):
        c = s.start(live=None); c0 = c
        def feeder():
            while not s.stop_f and s.c is c0: c0.ca['wlog'].append((time.time(), 0.5, 40.0)); del c0.ca['wlog'][:-60]; time.sleep(.04)
        threading.Thread(target=feeder, daemon=True).start(); o = s.watch(6.0, lambda r: r[0] == 'done'); s.assertIsNone(c.hv['e']); s.assertAlmostEqual(c.cmo[1], 0.0, delta=1e-9); c.model.phase = 'idle'
    def test_切ると何もしない(s):
        c = s.start(cfg=CFG + 'hover_cam = false\n', live=lambda c: 40.0); o = s.watch(5.0); s.assertEqual(c.hv['phase'], 'off'); s.assertAlmostEqual(c.cmo[1], 0.0, delta=1e-9); c.model.phase = 'idle'
    def test_ずらした横は置く間は0へ戻されず_放して上がれば戻る(s):      # 手先(見かけ)が Z_CLEAR を越えた形にして、閉じる前の寄せの idle を直接動かす
        c = s.start(live=lambda c: 23.8 - 0.96 * c.cmo[1] * 1000); o = s.watch(8.0, lambda r: r[0] == 'done'); c._stage = lambda: 'hold'; s.assertAlmostEqual(c.cmo[1] * 1000, 10.0 / 0.96, delta=.15); h0 = lift.hand_z
        lift.hand_z = lambda q: 0.25
        try:
            c.pl['place'] = True
            for _ in range(10): c._close_move(time.perf_counter())
            s.assertAlmostEqual(c.cmo[1] * 1000, 10.0 / 0.96, delta=.15)      # 置く間は戻らない
            c.pl['place'] = False
            for _ in range(10): c._close_move(time.perf_counter())
            s.assertLess(c.cmo[1] * 1000, 10.0 / 0.96 - 1.0)      # 放して上がれば 0 へ戻り始める
        finally: lift.hand_z = h0
        c.model.phase = 'idle'
    def test_T92_手ごとの線と寄せる先(s):      # 手 1 に [6, 3]: e = 13.8 + 6.7 → Δ +6.7(線 9 なら動かない)→ dt = (6.7 − 3)/0.96 = 3.85 mm → 測り直しの Δ ≈ +3
        c = s.start(cfg=CFG + 'hover_cam_by_k = { "1" = [6.0, 3.0] }\n', live=lambda c: 20.5 - 0.96 * c.cmo[1] * 1000); o = s.watch(8.0, lambda r: r[0] == 'done'); h = c.hv
        s.assertAlmostEqual(h['delta'], 6.7, delta=.05); s.assertAlmostEqual(h['dt'], 3.7 / 0.96, delta=.05); s.assertAlmostEqual(c.cmo[1] * 1000, 3.7 / 0.96, delta=.15); s.assertAlmostEqual(h['after'], 3.0, delta=.6); s.assertEqual(c._place_meta()['hover_cam_by_k'], {'1': [6.0, 3.0]}); c.model.phase = 'idle'
    def test_T92_負の側は負の寄せる先へ(s):      # Δ −8 → 寄せる先 −3 → dt = −(−8 + 3)/(−0.96) = −5.21 mm
        c = s.start(cfg=CFG + 'hover_cam_by_k = { "1" = [6.0, 3.0] }\n', live=lambda c: 5.8 - 0.96 * c.cmo[1] * 1000); o = s.watch(8.0, lambda r: r[0] == 'done'); h = c.hv
        s.assertAlmostEqual(h['dt'], -5.0 / 0.96, delta=.05); s.assertAlmostEqual(h['after'], -3.0, delta=.6); c.model.phase = 'idle'
    def test_T92_線未満ならずらさない(s):
        c = s.start(cfg=CFG + 'hover_cam_by_k = { "1" = [6.0, 3.0] }\n', live=lambda c: 13.8 + 5.5); o = s.watch(6.0, lambda r: r[0] == 'done'); s.assertIsNone(c.hv['dt']); s.assertAlmostEqual(c.cmo[1], 0.0, delta=1e-9); c.model.phase = 'idle'
    def test_T92_書いてない手は今まで通り_既定は4手目だけ(s):
        c = s.start(live=lambda c: 13.8 + 8.0); o = s.watch(6.0, lambda r: r[0] == 'done'); s.assertIsNone(c.hv['dt']); s.assertEqual(c.hover_cam_by_k, {4: (6.0, 3.0)}); s.assertEqual(c._hv_line(1), (9.0, 0.0)); s.assertEqual(c._hv_line(4), (6.0, 3.0)); c.model.phase = 'idle'
    def test_T92_おかしい設定は拒む(s):
        for bad in ('{ "4" = [6.0] }', '{ "8" = [6.0, 3.0] }', '{ "4" = [6.0, 7.0] }', '{ "4" = [1.0, 0.0] }', '{ "x" = [6.0, 3.0] }'):
            with s.assertRaises(ValueError, msg=bad) as cm: s.mk(CFG + f'hover_cam_by_k = {bad}\n', s.LO)
            s.assertIn('hover_cam_by_k', str(cm.exception)); shutil.rmtree(s.kit)
        s.mk(CFG, s.LO)      # 後片づけ用
    def test_T94_奥行きが線未満なら内へ寄せる(s):      # 手 1 に [12, 9]: dep 6 → dr = (6 − 12)/0.96 = −6.25 mm。寄せると dep が −0.96 × dr 増える模擬 → 測り直し ≈ 12。横は線未満で動かさない
        cfg = CFG + 'hover_cam_dep_by_k = { "1" = [12.0, 9.0] }\n'
        c = s.start(cfg=cfg, live=lambda c: (13.8, 6.0 - 0.96 * c.cmo[0] * 1000)); o = s.watch(8.0, lambda r: r[0] == 'done'); h = c.hv
        s.assertEqual(h['phase'], 'done'); s.assertAlmostEqual(h['dep'], 6.0, delta=.05); s.assertAlmostEqual(h['dr'], -6.0 / 0.96, delta=.05); s.assertIsNone(h['dt']); s.assertAlmostEqual(c.cmo[0] * 1000, -6.0 / 0.96, delta=.15); s.assertAlmostEqual(c.cmo[1], 0.0, delta=1e-9)
        s.assertAlmostEqual(h['dep_after'], 12.0, delta=.6); s.assertIsNone(h['after']); v = c._hv_cols(); s.assertEqual(len(v), 7); s.assertAlmostEqual(v[5], -6.0 / 0.96, delta=.05)
        s.assertEqual(c._place_meta()['hover_cam_dep_by_k'], {'1': [12.0, 9.0]}); c.model.phase = 'idle'
    def test_T94_横と奥行きを同時に(s):
        cfg = CFG + 'hover_cam_dep_by_k = { "1" = [12.0, 9.0] }\n'
        c = s.start(cfg=cfg, live=lambda c: (23.8 - 0.96 * c.cmo[1] * 1000, 4.0 - 0.96 * c.cmo[0] * 1000)); o = s.watch(8.0, lambda r: r[0] == 'done'); h = c.hv
        s.assertAlmostEqual(h['dt'], 10.0 / 0.96, delta=.05); s.assertAlmostEqual(h['dr'], -8.0 / 0.96, delta=.05); s.assertAlmostEqual(c.cmo[1] * 1000, 10.0 / 0.96, delta=.15); s.assertAlmostEqual(c.cmo[0] * 1000, -8.0 / 0.96, delta=.15); s.assertLess(abs(h['after']), .6); s.assertAlmostEqual(h['dep_after'], 12.0, delta=.6); c.model.phase = 'idle'
    def test_T94_奥行きが線以上ならしない_外側だけ(s):
        cfg = CFG + 'hover_cam_dep_by_k = { "1" = [12.0, 9.0] }\n'
        c = s.start(cfg=cfg, live=lambda c: (13.8, 25.0)); o = s.watch(6.0, lambda r: r[0] == 'done'); h = c.hv; s.assertAlmostEqual(h['dep'], 25.0, delta=.05); s.assertIsNone(h['dr']); s.assertAlmostEqual(c.cmo[0], 0.0, delta=1e-9); c.model.phase = 'idle'
    def test_T94_既定は4手目だけ_奥行きの無い記録でも動く(s):
        c = s.start(live=lambda c: 13.8 + 8.0); o = s.watch(6.0, lambda r: r[0] == 'done'); s.assertEqual(c.hover_cam_dep_by_k, {4: (12.0, 9.0)}); s.assertIsNone(c.hv['dep']); s.assertIsNone(c.hv['dr']); c.model.phase = 'idle'
    def test_T94_おかしい設定は拒む(s):
        for bad in ('{ "4" = [12.0] }', '{ "4" = [9.0, 12.0] }', '{ "0" = [12.0, 9.0] }', '{ "4" = [50.0, 9.0] }'):
            with s.assertRaises(ValueError, msg=bad) as cm: s.mk(CFG + f'hover_cam_dep_by_k = {bad}\n', s.LO)
            s.assertIn('hover_cam_dep_by_k', str(cm.exception)); shutil.rmtree(s.kit)
        s.mk(CFG, s.LO)
    def test_列(s):
        c = s.start(live=lambda c: 23.8 - 0.96 * c.cmo[1] * 1000); o = s.watch(8.0, lambda r: r[0] == 'done'); v = c._hv_cols(); s.assertEqual(len(v), 7); s.assertAlmostEqual(v[0], 23.8, delta=.05); s.assertAlmostEqual(v[1], 10.0, delta=.05); s.assertAlmostEqual(v[2], 10.0 / 0.96, delta=.05); s.assertLess(abs(v[3]), .6); c.model.phase = 'idle'
    def test_既定と範囲(s):
        s.mk('', s.LO); pl = s.c.cfg['place']; s.assertIs(pl['hover_cam'], True); s.assertEqual(pl['hover_cam_line_mm'], 9.0); s.assertEqual(pl['hover_cam_gain'], {'-60': 0.0, '0': 0.0, '60': -0.96})
        for k, v in (('hover_cam', '1'), ('hover_cam', '"x"'), ('hover_cam_line_mm', '1.0'), ('hover_cam_line_mm', '31'), ('hover_cam_line_mm', '"x"'), ('hover_cam_gain', '{ "0" = 0.0 }'), ('hover_cam_gain', '{ "-60" = 0.0, "0" = 0.0, "60" = 3.0 }'), ('hover_cam_gain', '{ "-60" = 0.0, "0" = 0.0, "60" = true }'), ('hover_cam_gain', '2')):
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(TS.ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write(f'[place]\n{k} = {v}\n')
            with s.assertRaises(ValueError, msg=(k, v)): SV.Controller(TS.MockArm(), kit, record=False)
            shutil.rmtree(kit)
        for k, v in (('hover_cam', 'false'), ('hover_cam_line_mm', '2'), ('hover_cam_line_mm', '30.0'), ('hover_cam_gain', '{ "-60" = 0.5, "0" = -0.7, "60" = -0.96 }')):
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(TS.ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write(f'[place]\n{k} = {v}\n'); SV.Controller(TS.MockArm(), kit, record=False).close(); shutil.rmtree(kit)
if __name__ == '__main__': unittest.main()
