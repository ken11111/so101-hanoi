"""(T109)待つ間に上の口のずれ e_top で奥行きを手前へ寄せる(hover_top_by_k)。模擬の腕。画像の値は wlog へ (横 e, 奥行き dep, 傾き, 口 e_top) で入れる(test_hover_cam と同じ)。
python server/test_hover_top.py   記録 docs/サブエージェント/進み/T109_結果.md"""
import os, sys, time, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import server as SV; import test_hover_cam as THC
ON = 'cam_top_k = [1]\nhover_top_by_k = { "1" = [10.5, 0.75, 8.0] }\n'
def lv(top):
    return lambda c: (13.8, 12.0, 20.0, None if top is None else top + 0.75 * c.cmo[0] * 1000)      # 横 e は基準どおり。口は dr −1 mm で −0.75(模擬)
class Top(unittest.TestCase):
    LO = THC.Hover.LO; mk = THC.Hover.mk; run_ = THC.Hover.run_; drive = THC.Hover.drive; start = THC.Hover.start; watch = THC.Hover.watch; tearDown = THC.Hover.tearDown
    def go(s, top, cfg=ON, sec=10.0):
        c = s.start(cfg=THC.CFG + cfg, live=lv(top)); o = s.watch(sec, lambda r: r[0] in ('done', 'off')); return c, o
    def test_目標を越えた分だけ手前へ寄せて測り直す(s):      # 口 14.25、目標 10.5 → dr = −3.75 / 0.75 = −5.0 mm。寄せた後 ≈ 10.5
        c, o = s.go(14.25); h = c.hv; s.assertEqual(h['phase'], 'done'); s.assertAlmostEqual(h['top'], 14.25, delta=.01); s.assertAlmostEqual(h['tdr'], -5.0, delta=.01); s.assertAlmostEqual(h['dr'], -5.0, delta=.01)
        s.assertAlmostEqual(c.cmo[0] * 1000, -5.0, delta=.15); s.assertAlmostEqual(h['top_after'], 10.5, delta=.2); s.assertIsNone(h['dt'])
        busy = [r for r in o if r[0] in SV.HV_BUSY]; s.assertEqual({r[2] for r in busy}, {'hold'})
        v = c.cam_ov(); s.assertEqual(v['top_goal_mm'], 10.5); s.assertAlmostEqual(v['hover']['tdr'], -5.0, delta=.01); c.model.phase = 'idle'
    def test_T110_大きな寄せは3mmずつ止めながら(s):      # 口 15.6 → −6.8 mm(上限 8)。−3・−6 で 0.4 秒止まってから次の段へ(192046 の 7 手目は続けて動かして肩の追従で止まった)
        c = s.start(cfg=THC.CFG + ON, live=lv(15.6)); tr = []; t0 = time.time()
        while time.time() - t0 < 10.0:
            s.drive(s.lo, .05); tr.append((time.time(), c.cmo[0] * 1000, c.hv['phase']))
            if c.hv['phase'] in ('done', 'off'): break
        s.assertEqual(c.hv['phase'], 'done'); s.assertAlmostEqual(c.cmo[0] * 1000, -6.8, delta=.15)
        for lvl in (-3.0, -6.0):
            at = [x[0] for x in tr if abs(x[1] - lvl) < 1e-6 and x[2] == 'shift']; s.assertTrue(at, lvl); s.assertGreaterEqual(at[-1] - at[0], .3, lvl)
        mv = [abs(tr[i + 1][1] - tr[i][1]) for i in range(len(tr) - 1)]; s.assertLessEqual(max(mv), 20.0 * .05 + 1e-6 + 2.0)      # 1 周期の動きは cm_rate の内(模擬の周期のゆらぎ込み)
        c.model.phase = 'idle'
    def test_目標の内なら寄せない(s):      # 口 10.9(目標 + 0.4 < 0.5)
        c, o = s.go(10.9); h = c.hv; s.assertEqual(h['phase'], 'done'); s.assertIsNone(h['tdr']); s.assertIsNone(h['dr']); s.assertAlmostEqual(c.cmo[0], 0.0, delta=1e-9); c.model.phase = 'idle'
    def test_手前側だけ_外へは寄せない(s):      # 口 6.0(目標より小)→ 寄せない
        c, o = s.go(6.0); s.assertIsNone(c.hv['tdr']); s.assertAlmostEqual(c.cmo[0], 0.0, delta=1e-9); c.model.phase = 'idle'
    def test_上限8mm(s):
        c, o = s.go(30.0); s.assertAlmostEqual(c.hv['tdr'], -8.0, delta=.01); s.assertAlmostEqual(c.cmo[0] * 1000, -8.0, delta=.15); c.model.phase = 'idle'
    def test_測れなければ寄せない(s):
        c, o = s.go(None); h = c.hv; s.assertEqual(h['phase'], 'done'); s.assertIsNone(h['top']); s.assertIsNone(h['tdr']); s.assertAlmostEqual(c.cmo[0], 0.0, delta=1e-9); c.model.phase = 'idle'
    def test_上の口を測らない手では寄せない(s):
        c, o = s.go(14.25, cfg='cam_top_k = [7]\nhover_top_by_k = { "1" = [10.5, 0.75, 8.0] }\n'); s.assertIsNone(c.hv['tdr']); s.assertIsNone(c.cam_ov()['top_goal_mm']); s.assertAlmostEqual(c.cmo[0], 0.0, delta=1e-9); c.model.phase = 'idle'
class Cfg(unittest.TestCase):
    mk = THC.Hover.mk; LO = THC.Hover.LO
    def tearDown(s): THC.TS.Place.tearDown(s)
    def test_既定と範囲(s):
        s.mk(THC.CFG, s.LO); s.assertEqual(s.c.hover_top_by_k, {7: (10.5, 0.75, 10.0)}); s.assertEqual(s.c._place_meta()['hover_top_by_k'], {'7': [10.5, 0.75, 10.0]})
        for bad in ('{ "8" = [10.5, 0.75, 8.0] }', '{ "7" = [10.5, 0.75] }', '{ "7" = [10.5, 0.1, 8.0] }', '{ "7" = [10.5, 0.75, 13.0] }', '{ "7" = [40.0, 0.75, 8.0] }'):
            with s.assertRaises(ValueError): s.mk(THC.CFG + f'hover_top_by_k = {bad}\n', s.LO)
        s.mk(THC.CFG, s.LO)
    def test_画面で目標と上限を変える_読み直しても保つ(s):
        s.mk(THC.CFG, s.LO); c = s.c
        c.post('/v1/hover_top', {'k': 7, 'goal_mm': 9.0, 'max_mm': 12.0}); s.assertEqual(c.hover_top_by_k[7], (9.0, 0.75, 12.0)); s.assertEqual(c.status()['hover_top'], {'7': [9.0, 0.75, 12.0]})
        c.reload_local(); s.assertEqual(c.hover_top_by_k[7], (9.0, 0.75, 12.0))      # 係数は設定のまま、目標・上限は画面の値
        for bad in ({'k': 8, 'goal_mm': 9.0, 'max_mm': 8.0}, {'k': 7, 'goal_mm': 9.0, 'max_mm': 13.0}, {'k': 7, 'goal_mm': 31.0, 'max_mm': 8.0}, {'k': 7, 'goal_mm': True, 'max_mm': 8.0}, {'k': 7, 'goal_mm': 9.0}):
            with s.assertRaises(ValueError): c.post('/v1/hover_top', bad)
        s.assertEqual(c.hover_top_by_k[7], (9.0, 0.75, 12.0))
if __name__ == '__main__': unittest.main()
