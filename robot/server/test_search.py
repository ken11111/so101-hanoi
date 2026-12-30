"""(T66・T67)置く間に当たったら、手をずらして負荷が落ちる向きを探して下ろし直す(search_*)。
python server/test_search.py   模擬の腕。負荷は作り物(横が −1 mm より内なら通る)。記録 docs/サブエージェント/進み/T66_結果.md、T67_結果.md
T67: 腕へ送った角度(arm.goal)から出した手先の位置で見る。台座の模擬 = 実際の手先が floor より下へは行けず(書かれた角度を捨てる)、pan_free より内(横 −)なら通る"""
import math, os, shutil, sys, tempfile, time, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import server as SV, lift; import test_server as TS; from mock_arm import MockArm
ROOT = TS.ROOT
class StandArm(MockArm):
    floor = 135.5; pan_free = -math.degrees(0.0015 / SV.R_PAN); load_off = False; log = None; ld_free = -1.0      # ld_free: 当たっていないときの肩の負荷(T74: + = 引き上げの向き)
    def __init__(s, *a, **k): super().__init__(*a, **k); s.blocked = False; s.pulse = 0
    def write(s, deg):
        s.blocked = lift.hand_z(deg) * 1000 < s.floor and not deg[0] < s.pan_free
        if not s.blocked: super().write(deg)
    def telemetry(s):
        d = super().telemetry(); ld = -30.0 if s.blocked and not s.load_off else s.ld_free
        if s.pulse: s.pulse -= 1; ld = -30.0
        d['load'] = [0, ld, 0, 0, 0, 0]; return d
def gz(a): return lift.hand_z(a.goal) * 1000
class Search(unittest.TestCase):
    LO = TS.Place.LO; mk = TS.Place.mk; tearDown = TS.Place.tearDown; run_ = TS.Place.run_; drive = TS.Place.drive
    CFG = '[place]\nsearch_load_pct = 8.0\nsearch_dirs_mm = [[0, 2], [0, -2], [2, 0]]\nsearch_rate_mm_s = 20.0\n'
    def start(s, cfg, ok_if=None):
        s.mk(cfg, s.LO); s.run_(); s.c.pl = dict(key=(s.c.model.t0, 0), checked=True, entered=True, hold_end=0.0, place=False)
        tel = s.arm.telemetry
        def f():
            ok = ok_if is not None and ok_if(s.c.cmo); return {**tel(), 'load': [0, -1.0 if ok else -30.0, 0, 0, 0, 0]}
        s.arm.telemetry = f
    def mk_stand(s, cfg, **kw):
        s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/'); open(s.kit + '/config/local.toml', 'w', encoding='utf-8').write(cfg)
        s.arm = StandArm(start=s.LO); [setattr(s.arm, k, v) for k, v in kw.items()]; s.c = SV.Controller(s.arm, s.kit, record=False); time.sleep(.2); s.c.post('/v1/torque', {'on': True}); time.sleep(.1)
        s.run_(); s.c.pl = dict(key=(s.c.model.t0, 0), checked=True, entered=True, hold_end=0.0, place=False)
    def watch(s, sec, f=None, rel=False):
        out = []; t = time.time(); z0 = gz(s.arm)      # rel = 真: 腕へ書いた手先の高さを、始めの高さからの差で出す(T90: 探しの上げ下げは指令の関節で動くので、指令との差では見えない)
        while time.time() - t < sec:
            s.drive(s.LO, .05); cz = z0 if rel else lift.hand_z(s.c.safe.cmd) * 1000; out.append((s.c.sr['phase'], gz(s.arm) - cz, s.arm.goal[0], s.c.sr['i'], s.c.safe.state))
            if f and f(out[-1]): break
        return out
    def test_腕へ送る角度が動く(s):      # (T90)腕へ書いた角度の手先が、始めの高さに対し、up で +lift、move で横、lower で −probe(下限は probe)。上げ下げは指令の関節(cmo は 0 のまま)
        s.mk_stand('[place]\nsearch_load_pct = 8.0\nsearch_lift_mm = 3.0\nsearch_probe_mm = 4.0\nsearch_dirs_mm = [[0, 2], [0, -2]]\nsearch_rate_mm_s = 20.0\n')
        o = s.watch(4.0, lambda r: r[0] == 'pass', rel=True); ph = [r[0] for r in o]; s.assertEqual(o[-1][0], 'pass', ph); s.assertEqual(s.c.cmo[2], 0.0); s.assertAlmostEqual(s.c.sr['dz'], 0.0, delta=.05)      # pass では指令の上げ下げ dz が 0 に戻っている
        up = [r for r in o if r[0] in ('home', 'move')]; s.assertAlmostEqual(max(r[1] for r in up), 3.0, delta=.3)      # up: +3.0 mm
        mv = [r for r in o if r[0] == 'lower' and r[3] == 2]; s.assertTrue(mv)
        k = math.degrees(0.002 / SV.R_PAN); s.assertAlmostEqual(mv[0][2], -k, delta=k * .15)      # move: 横 −2 mm(= 土台の角度)
        s.assertAlmostEqual(min(r[1] for r in o), -4.0, delta=1.0)      # lower: −4.0 mm(実際に下りた)
        s.assertAlmostEqual(o[-1][1], 0.0, delta=.6); s.c.model.phase = 'idle'
    def test_指令が先走っても_実際の高さ_足す_liftへ戻る(s):      # (T68)指令が実際より 8 mm 下。up のあと、腕へ送った指令の手先 = 実際 + lift。押して沈んでも通ったにならない
        s.mk_stand('[place]\nsearch_load_pct = 8.0\nsearch_lift_mm = 3.0\nsearch_probe_mm = 4.0\nsearch_dirs_mm = [[0, 2], [2, 0]]\nsearch_rate_mm_s = 20.0\n')
        s.arm.pan_free = -99.0; z0 = lift.hand_z(s.arm.goal) * 1000; s.arm.floor = z0 - 0.5; s.c.cmo[2] = -0.008; sent = []; w0 = s.arm.write
        def w(deg): sent.append(lift.hand_z(deg) * 1000); w0(deg)
        s.arm.write = w; za = z0; ph = []
        for _ in range(100):
            s.drive(s.LO, .05); ph.append(s.c.sr['phase'])
            if s.c.sr['phase'] in ('home', 'move'): break
        s.assertIn(ph[-1], ('home', 'move')); s.drive(s.LO, .1)
        e = s.c.sr['e']; s.assertLess(e, -6.0)      # 8 mm + assist の補正の分
        s.assertAlmostEqual(sent[-1], za + 3.0, delta=1.0, msg=(sent[-1], za)); s.assertAlmostEqual(s.c.sr['b'][2] * 1000, -8.0 - e, delta=.01)
        o = s.watch(8.0, lambda r: r[0] in ('pass', 'fail')); s.assertNotIn('pass', [r[0] for r in o]); s.c.model.phase = 'idle'
    def test_1点のふらつきでは始まらない(s):
        s.mk_stand('[place]\nsearch_load_pct = 8.0\nsearch_dirs_mm = [[0, -2]]\n', load_off=True); s.arm.pulse = 1; o = s.watch(.6); s.assertEqual({r[0] for r in o}, {'idle'}); s.assertEqual(s.c.cmo, [0.0, 0.0, 0.0])
        s.arm.pulse = 10 ** 6; o = s.watch(.6); s.assertNotIn('idle', {r[0] for r in o[-2:]}); s.c.model.phase = 'idle'      # 続けば始まる
    def test_指令だけ下りても通ったにならない(s):
        s.mk_stand('[place]\nsearch_load_pct = 8.0\nsearch_dirs_mm = [[0, 2], [2, 0]]\nsearch_rate_mm_s = 20.0\n'); s.arm.pulse = 6      # 始めだけ負荷。あとは負荷なし(腕は台座で止まったまま)
        o = s.watch(8.0, lambda r: r[0] in ('pass', 'fail')); ph = [r[0] for r in o]; s.assertNotIn('pass', ph); s.assertEqual(o[-1][0], 'fail', ph); s.assertIn('lower', ph); s.c.model.phase = 'idle'
    def test_2回目の当たりでまた探す(s):
        s.mk_stand('[place]\nsearch_load_pct = 8.0\nsearch_dirs_mm = [[0, 2], [0, -2], [2, 0]]\nsearch_rate_mm_s = 20.0\n')
        o = s.watch(5.0, lambda r: r[0] == 'pass'); s.assertEqual(o[-1][0], 'pass'); i1 = s.c.sr['i']; s.assertEqual(i1, 2)      # 2 つ目(横 −)で通る
        s.arm.pan_free = -99.0; o = s.watch(3.0, lambda r: r[3] > i1 or r[0] == 'fail'); s.assertGreater(s.c.sr['i'], i1, [r[0] for r in o][-10:])      # 台座が動いて、また当たる → 続き(3 つ目)から
        s.assertEqual(s.c.sr['t0'] is not None, True); s.c.model.phase = 'idle'
    def test_持ち上げのあと_cmoは0へ戻る(s):
        s.mk_stand('', **{}); s.c.close(); shutil.rmtree(s.kit); s.mk(s.CFG, TS.Place.HI); s.run_(); s.c.cmo[:] = [0.002, -0.002, 0.004]
        s.drive(TS.Place.HI, 1.5); s.assertEqual([round(x, 6) for x in s.c.cmo], [0.0, 0.0, 0.0]); s.c.model.phase = 'idle'
    def test_2つ目の向きで通る(s):
        s.start(s.CFG, lambda c: c[1] < -0.001); s.drive(s.LO, 3.0); sr = s.c.sr
        s.assertEqual(sr['phase'], 'pass'); s.assertEqual(sr['i'], 2); s.assertEqual((sr['dr'], sr['dt']), (0.0, -2.0)); s.assertEqual(s.c.safe.state, 'MOVING')
        s.assertAlmostEqual(s.c.cmo[1] * 1000, -2.0, delta=.01); s.assertAlmostEqual(s.c.cmo[2], 0.0, delta=1e-6)
        s.assertEqual(s.c.cfg['place']['search_dirs_mm'], [[0.0, 2.0], [0.0, -2.0], [2.0, 0.0]]); s.c.model.phase = 'idle'
    def test_全部だめで止まる(s):
        s.start(s.CFG, None); s.drive(s.LO, 6.0); st = s.c.status()
        s.assertEqual(s.c.sr['phase'], 'fail'); s.assertEqual(st['state'], 'STOPPED'); s.assertIn('探しても入らない', st['reason']); s.c.model.phase = 'idle'
    def test_既定では働かない(s):
        for cfg in ('', '[place]\nsearch_load_pct = 8.0\n', '[place]\nsearch_dirs_mm = [[0, 2]]\n'):
            s.start(cfg, None); s.drive(s.LO, .6); s.assertEqual(s.c.sr['phase'], 'idle'); s.assertEqual(s.c.cmo, [0.0, 0.0, 0.0]); s.assertEqual(s.c.safe.state, 'MOVING'); s.c.model.phase = 'idle'; s.tearDown()
        s.mk('', s.LO)
    def lead(s, extra, **kw):      # (T69)指令が実際より先走る(肩の指令 − 実際 < 0)。負荷なし。追従の止まり 2.5°
        s.mk_stand('[safety]\nplace_follow_deg = 2.5\n[place]\nsearch_load_pct = 8.0\nsearch_dirs_mm = [[0, 2]]\nsearch_rate_mm_s = 20.0\n' + extra, load_off=True, floor=1e4, **kw)      # floor が高い = 腕は書かれた角度を捨てて動かない(差が開いたまま)
        q = list(s.LO); q[1] -= 3.0; o = []
        t = time.time()
        while time.time() - t < 1.0:
            s.drive(q, .05); o.append((s.c.sr['phase'], s.c.safe.state, s.c.safe.reason))
        return o
    def test_先走りで追従の差が大きくなっても_止まらず探す(s):      # search_follow_deg = 1.0: 追従 2.5° の止まりより先に探しが始まる
        o = s.lead('search_follow_deg = 1.0\n'); s.assertTrue(any(r[0] in ('up', 'home', 'move', 'lower', 'ret') for r in o), o[-1]); s.assertFalse(any('指令 − 実際' in r[2] for r in o), o[-1]);      # 探しが始まり、追従の止まりでは止まらない(探しが尽きて止まるのは別)
        s.c.model.phase = 'idle'
    def test_search_follow_deg_0なら今までどおり(s):      # 探しは負荷待ちのまま始まらず、追従の止まりで STOPPED
        o = s.lead(''); s.assertEqual({r[0] for r in o}, {'idle'}); s.assertEqual(o[-1][1], 'STOPPED'); s.assertIn('指令 − 実際', o[-1][2]); s.c.model.phase = 'idle'
    def test_探しの途中でSTOPPEDのあと_次の回で止めない(s):
        s.mk_stand(s.CFG); s.drive(s.LO, 1.0); s.assertIn(s.c.sr['phase'], ('up', 'home', 'move', 'lower', 'ret'))
        s.c.safe.stop('試験', s.c.present); time.sleep(.2); s.assertEqual(s.c.sr['phase'], 'idle'); s.assertEqual(s.c.place_pause(time.perf_counter()), '')
        s.c.sr.update(phase='up', key=(s.c.model.t0, 0)); s.run_(); s.assertEqual(s.c.sr['key'][0] != s.c.model.t0, True); s.assertEqual(s.c.place_pause(time.perf_counter()), ''); s.c.model.phase = 'idle'      # 新しい回(t0 が変わる)で、段が残っていても止めない
    def test_引き上げの向きの負荷なら_追従の差でも探さない(s):      # (T74)012657 回 3 の 6 手目: 負荷 +6〜+16 % で追従の差が 1° を越え、探しが空回りした
        o = s.lead('search_follow_deg = 1.0\n', ld_free=13.0); s.assertEqual({r[0] for r in o}, {'idle'}, o[-1]); s.c.model.phase = 'idle'
    def test_放し始めたあとは_新しい探しを始めない(s):      # (T74)ハンドの指令が、置く間に入った時より 3° 以上開いたら、当たりでも探さない
        s.mk_stand(s.CFG); s.c.pl['gc0'] = -100.0; o = s.watch(1.0); s.assertEqual({r[0] for r in o}, {'idle'}, o[-1]); s.c.model.phase = 'idle'
    def test_search_follow_degの範囲外を拒む(s):
        s.c = type('X', (), {'close': lambda *_: None})(); s.kit = tempfile.mkdtemp()
        for v in (0.2, 5.1, -1, 'x'):
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write(f'[place]\nsearch_follow_deg = {v!r}\n'.replace("'", '"'))
            with s.assertRaises(ValueError, msg=v): SV.Controller(MockArm(), kit, record=False)
            shutil.rmtree(kit)
    def test_範囲外を拒む(s):
        for k, v in (('search_load_pct', 51), ('search_load_pct', 0.5), ('search_lift_mm', 11), ('search_hit_s', 1.1), ('search_hit_s', -0.1), ('search_rate_mm_s', 0), ('search_probe_mm', 11), ('search_max_s', 31), ('search_pan_first', 1),
                     ('search_dirs_mm', [[0, 6]]), ('search_dirs_mm', [[0, 1]] * 7), ('search_dirs_mm', [[0]]), ('search_dirs_mm', 'x')):
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write(f'[place]\n{k} = {v!r}\n'.replace("'", '"'))
            with s.assertRaises(ValueError, msg=(k, v)): SV.Controller(MockArm(), kit, record=False)
            shutil.rmtree(kit)
        for k, v in (('search_lift_mm', 10), ('search_hit_s', 0), ('search_hit_s', 1)):      # 範囲の端は通る
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write(f'[place]\n{k} = {v}\n'); c = SV.Controller(MockArm(), kit, record=False); c.close(); shutil.rmtree(kit)
        s.kit = tempfile.mkdtemp(); s.c = type('X', (), {'close': lambda *_: None})()
if __name__ == '__main__': unittest.main()
