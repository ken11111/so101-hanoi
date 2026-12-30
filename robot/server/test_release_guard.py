"""(T79)放す前の確かめ(release_guard)。置く間に、方策が指を開き始めた(rel)瞬間に、直前 0.25 秒の肩の負荷の平均が線より負なら、放さずに上げて止める。
python server/test_release_guard.py   模擬の腕(test_search の StandArm)。記録 docs/サブエージェント/進み/T79_結果.md"""
import os, shutil, sys, tempfile, time, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import server as SV, lift; import test_server as TS; import test_search as TSR
class Guard(unittest.TestCase):
    LO = TS.Place.LO; mk = TS.Place.mk; tearDown = TS.Place.tearDown; run_ = TS.Place.run_; drive = TS.Place.drive; mk_stand = TSR.Search.mk_stand; watch = TSR.Search.watch
    def go(s, cfg, ld, ld_after=None, rel_at=1.0, **kw):
        """置く間で ld[%] のまま rel_at 秒進め、ハンドの指令が gc0 + 10° の開く側へ(rel が真)。そのあと 0.6 秒"""
        s.mk_stand(cfg, load_off=True, ld_free=ld, floor=-1e4, **kw); s.drive(s.LO, rel_at)
        s.assertTrue(s.c.pl.get('place'), s.c.pl); s.gc0 = s.c.pl['gc0']
        if ld_after is not None: s.arm.ld_free = ld_after
        s.c.safe.cmd[5] = s.gc0 + 10.0; s.drive(s.LO, .6); return s.c
    def test_着座なら止まらず開く(s):
        c = s.go('', 2.5); s.assertEqual(c.safe.state, 'MOVING'); s.assertEqual(c.pl.get('guard'), 'ok'); s.assertAlmostEqual(c.pl['ld_rel'], 2.5, delta=.01); c.model.phase = 'idle'
    def test_棒の先なら放さず上げて止まる(s):
        s.mk_stand('[place]\nrelease_retry_max = 0\n', load_off=True, ld_free=-3.0, floor=-1e4); s.drive(s.LO, 1.0); gc0 = s.c.pl['gc0']; z0 = lift.hand_z(s.c.present) * 1000
        s.c.safe.cmd[5] = gc0 + 10.0; s.drive(s.LO, .1); c = s.c
        s.assertEqual(c.safe.state, 'STOPPED'); s.assertIn('放す前の確かめ', c.safe.reason); s.assertEqual(c.pl.get('guard'), 'stop'); s.assertAlmostEqual(c.pl['ld_rel'], -3.0, delta=.01)
        s.assertLessEqual(c.safe.cmd[5], gc0); s.assertIsNotNone(c.safe.backoff); s.assertLessEqual(c.safe.backoff[5], gc0)
        s.assertAlmostEqual(lift.hand_z(c.safe.backoff[:5]) * 1000 - z0, c.safe.cfg.place_backoff_mm, delta=1.0)      # 今より place_backoff_mm(20 mm)上
        c.model.phase = 'idle'
    def test_guard_falseなら止まらない(s):
        c = s.go('[place]\nrelease_guard = false\n', -3.0); s.assertEqual(c.safe.state, 'MOVING'); s.assertIn(c.pl.get('guard'), (None, '')); s.assertAlmostEqual(c.pl['ld_rel'], -3.0, delta=.01); c.model.phase = 'idle'
    def test_1点だけ負なら平均は正で止まらない(s):
        s.mk_stand('', load_off=True, ld_free=3.0, floor=-1e4); s.drive(s.LO, 1.0); s.arm.pulse = 0
        ld = s.arm.telemetry; n = [0]
        def f():
            n[0] += 1; d = ld(); d['load'] = [0, -8.0 if n[0] == 3 else 3.0, 0, 0, 0, 0]; return d      # 直近の数点のうち 1 つだけ −8
        s.arm.telemetry = f; s.drive(s.LO, .1); n[0] = 0; s.c.safe.cmd[5] = s.c.pl['gc0'] + 10.0; s.drive(s.LO, .2); c = s.c
        s.assertEqual(c.safe.state, 'MOVING'); s.assertEqual(c.pl.get('guard'), 'ok'); s.assertGreater(c.pl['ld_rel'], 0); c.model.phase = 'idle'
    def test_1つの手で2回目は判断しない(s):
        c = s.go('', 2.5); s.assertEqual(c.pl.get('guard'), 'ok'); m = c.pl['ld_rel']; s.arm.ld_free = -10.0; s.drive(s.LO, .8)
        s.assertEqual(c.safe.state, 'MOVING'); s.assertEqual(c.pl.get('guard'), 'ok'); s.assertEqual(c.pl['ld_rel'], m); c.model.phase = 'idle'
    def test_探しの途中ならskip(s):
        s.mk_stand('', load_off=True, ld_free=-3.0, floor=-1e4); s.drive(s.LO, 1.0); s.c.sr['phase'] = 'lower'; s.c.sr['key'] = s.c.pl['key']; s.c.safe.cmd[5] = s.c.pl['gc0'] + 10.0; s.drive(s.LO, .1); c = s.c
        s.assertNotIn('放す前の確かめ', c.safe.reason or ''); s.assertEqual(c.pl.get('guard'), 'skip'); c.model.phase = 'idle'
    def test_値が足りなければ判断せず記録だけ(s):
        s.mk_stand('', load_off=True, ld_free=-3.0, floor=-1e4); s.drive(s.LO, 1.0); tel = s.arm.telemetry
        def f(): d = tel(); d['load'] = None; return d
        s.arm.telemetry = f; s.drive(s.LO, .6); s.c.safe.cmd[5] = s.c.pl['gc0'] + 10.0; s.drive(s.LO, .2); c = s.c
        s.assertNotEqual(c.safe.state, 'STOPPED'); s.assertIsNone(c.pl['ld_rel']); s.assertIn(c.pl.get('guard'), (None, '')); c.model.phase = 'idle'
    def test_既定と範囲(s):
        s.mk('', s.LO); pl = s.c.cfg['place']; s.assertIs(pl['release_guard'], True); s.assertEqual(pl['release_guard_load_pct'], 0.0)
        for k, v in (('release_guard_load_pct', 10.5), ('release_guard_load_pct', -10.5), ('release_guard_load_pct', 'x'), ('release_guard', 1), ('release_guard', '"x"')):
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(TS.ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write(f'[place]\n{k} = {v}\n')
            with s.assertRaises(ValueError, msg=(k, v)): SV.Controller(TS.MockArm(), kit, record=False)
            shutil.rmtree(kit)
        for k, v in (('release_guard_load_pct', 10), ('release_guard_load_pct', -10)):
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(TS.ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write(f'[place]\n{k} = {v}\n'); SV.Controller(TS.MockArm(), kit, record=False).close(); shutil.rmtree(kit)
    def test_motorcsvの列(s):
        import csv; s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(TS.ROOT + '/config/common.toml', s.kit + '/config/'); open(s.kit + '/config/local.toml', 'w').write('')
        s.arm = TSR.StandArm(start=s.LO); s.arm.load_off = True; s.arm.ld_free = 2.5; s.arm.floor = -1e4; s.c = SV.Controller(s.arm, s.kit, record=True); time.sleep(.2); s.c.post('/v1/torque', {'on': True}); time.sleep(.1); s.run_()
        s.c.pl = dict(key=(s.c.model.t0, 0), checked=True, entered=True, hold_end=0.0, place=False); s.drive(s.LO, 1.0); s.c.safe.cmd[5] = s.c.pl['gc0'] + 10.0 if s.c.pl.get('gc0') is not None else 0.0
        s.drive(s.LO, .5); s.c.model.phase = 'idle'; s.c.f.flush(); rows = list(csv.DictReader(open(os.path.join(s.c.dir, 'motor.csv'), encoding='utf-8')))
        h = list(rows[0]); i = h.index('release_load_pct'); s.assertEqual(h[i:i + 2], ['release_load_pct', 'release_guard']); s.assertEqual(h[i + 2:i + 5], ['retry_phase', 'retry_i', 'retry_m_pct']); s.assertEqual(h[i - 1], 'search_e_mm'); last = rows[-1]; s.assertEqual(last['release_guard'], 'ok'); s.assertAlmostEqual(float(last['release_load_pct']), 2.5, delta=.01); s.assertEqual(rows[0]['release_guard'], ''); s.assertEqual(rows[0]['release_load_pct'], '')
if __name__ == '__main__': unittest.main()
