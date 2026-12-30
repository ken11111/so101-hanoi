"""(T82)放す前の確かめで止める判断になった手を、止める代わりに、握ったまま棒の先より上(z_enter)へ戻し、ずらして下ろし直し、もう一度確かめる(release_retry_*)。
python server/test_release_retry.py   模擬の腕(test_search の StandArm)。記録 docs/サブエージェント/進み/T82_結果.md
負荷は作り物: 下ろし直しの前(idle)は −3 %(棒の先に乗っている)。下ろし直しの n 回目の lower・check の負荷は、LOADS[n](なければ −3 %)。up・move は 0.5 %"""
import os, shutil, sys, tempfile, threading, time, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import server as SV, lift; import test_server as TS; import test_search as TSR
class Retry(unittest.TestCase):
    LO = TS.Place.LO; mk = TS.Place.mk; run_ = TS.Place.run_; drive = TS.Place.drive; mk_stand = TSR.Search.mk_stand
    def tearDown(s):
        s.stop_f = True
        if getattr(s, 'c', None) is not None: TS.Place.tearDown(s); s.c = None
    def prep(s, cfg, loads, sink=-0.02, base=-3.0, sag=None, live=None, hover=None):
        """置く間に入って 1 秒。腕を sink[m] だけ棒の先へ沈めた形(cmo[2])にして、負荷を LOADS で作る"""
        s.loads = loads; s.mk_stand(cfg, load_off=True, ld_free=3.0, floor=-1e4)
        if sag:      # (T82b)指令より実際が sag(c)[m] だけ下(+)・上(−)にとどまる腕。write の角度を、手先の高さで sag だけずらして書く
            w0 = s.arm.write; s.arm.write = lambda deg: w0(lift.up(list(deg), -sag(s.c))); s.c.assist.limit = 0.0      # assist(腕の定常偏差の補正)を切る。切らないと、模擬の「重さの下がり」を補正してしまう
        s.stop_f = False
        if live is not None:      # (T85)画像の e(cam_watch の結果)の代わりに、live(c) の値を 0.04 秒ごとに wlog へ入れる。dir を空でなくして、_camcheck と retry が画像を使う形にする(画像そのものは読まない)
            s.c.dir = '/nonexistent'
            c0 = s.c
            def feeder():
                while not s.stop_f and s.c is c0:
                    e = live(c0)
                    if e is not None: c0.ca['wlog'].append((time.time(), 0.1, e)); del c0.ca['wlog'][:-60]
                    time.sleep(.04)
            s.th_f = threading.Thread(target=feeder, daemon=True); s.th_f.start()
        s.drive(s.LO, 1.0); s.assertTrue(s.c.pl.get('place'), s.c.pl); s.gc0 = s.c.pl['gc0']
        if hover is not None: s.c.ca['hover'] = dict(key=s.c.pl['key'], vals=[hover] * 5)      # 待つ間の e
        tel = s.arm.telemetry
        def f():
            d = tel(); rr = s.c.rr; ph = rr['phase']
            d['load'] = [0, base if ph == 'idle' else (loads.get(rr['n'], -3.0) if ph in ('lower', 'check') else 0.5), 0, 0, 0, 0]; return d
        s.arm.telemetry = f; s.c.cmo[2] = sink; s.drive(s.LO, .8); s.z_sunk = lift.hand_z(s.arm.goal) * 1000; return s.c
    def hdrive(s, q, sec):
        """drive と同じだが、方策の時計が止まっている間(place_pause = 'hold')は、実際のモデルの糸と同じく、目標を指令に合わせる(T88: 下ろし直しは指令を動かすので、LO を送り続けると引き戻される)。ハンドの開く目標は gc0 + 20° のまま"""
        t = time.time()
        while time.time() - t < sec:
            c = s.c; hold = c.place_pause(time.perf_counter()) == 'hold'; tgt = (list(c.safe.cmd[:5]) + [q[5]]) if hold else q
            try: c.post('/v1/target', {'deg': tgt, 'source': 'model'})
            except ValueError: return
            time.sleep(.02)
    def run_open(s, until=None, sec=25.0, want=True):
        """方策がハンドを gc0 + 20° へ開こうとし続ける(target の [5])。0.05 秒ごとに記録。until(行)が真なら終わる"""
        q = list(s.LO[:5]) + [s.gc0 + 20.0]; out = []; t = time.time()
        while time.time() - t < sec:
            s.hdrive(q if want else s.LO, .05); c = s.c; z = lift.hand_z(s.arm.goal) * 1000
            out.append(dict(ph=c.rr['phase'], n=c.rr['n'], cmo=list(c.cmo), g=c.safe.cmd[5], z=z, st=c.safe.state, pause=c.place_pause(time.perf_counter()), tg=None if c.safe.target is None else c.safe.target[5], i=c.rr['i'], lim=c.up_lim, place=bool(c.pl.get('place'))))
            if until and until(out[-1]): break
        return out
    def test_1回目で着座なら止まらず放す(s):
        c = s.prep('', {1: 2.5}); o = s.run_open(lambda r: r['ph'] == 'done', 20)
        s.assertEqual(o[-1]['ph'], 'done', [r['ph'] for r in o][-5:]); s.assertEqual(c.safe.state, 'MOVING'); s.assertEqual(c.rr['n'], 1); s.assertAlmostEqual(c.rr['m'], 2.5, delta=.01); s.assertEqual(c.pl.get('guard'), 'retry')
        s.drive(s.LO[:5] + [s.gc0 + 20.0], 1.0); s.assertGreater(c.safe.cmd[5], s.gc0 + 3); s.assertEqual(c.safe.state, 'MOVING'); s.assertEqual(c.rr['phase'], 'done'); s.assertEqual(c.place_pause(time.perf_counter()), ''); c.model.phase = 'idle'
    def test_2回とも負なら2回試して止まる(s):
        c = s.prep('', {1: -2.0, 2: -1.0}); o = s.run_open(lambda r: r['st'] == 'STOPPED', 40)
        s.assertEqual(o[-1]['st'], 'STOPPED', [r['ph'] for r in o][-5:]); s.assertIn('下ろし直し 2 回', c.safe.reason); s.assertIn('放す前の確かめ', c.safe.reason); s.assertEqual(c.pl.get('guard'), 'stop')
        s.assertEqual(c.rr['n'], 2); s.assertLessEqual(c.safe.cmd[5], s.gc0); s.assertIsNotNone(c.safe.backoff); c.model.phase = 'idle'
    def test_最大0ならT79と同じで止まる(s):
        c = s.prep('[place]\nrelease_retry_max = 0\n', {}); o = s.run_open(lambda r: r['st'] == 'STOPPED', 5)
        s.assertEqual(o[-1]['st'], 'STOPPED'); s.assertIn('放す前の確かめ', c.safe.reason); s.assertNotIn('下ろし直し', c.safe.reason); s.assertEqual(c.rr['phase'], 'idle'); s.assertLessEqual(c.safe.cmd[5], s.gc0); c.model.phase = 'idle'
    def test_下ろし直しの間ハンドは_gc0より開かない(s):
        c = s.prep('', {2: 2.5}); o = s.run_open(lambda r: r['ph'] == 'done', 30); busy = [r for r in o if r['ph'] in SV.RR_BUSY]
        s.assertGreater(len(busy), 20); s.assertLessEqual(max(r['g'] for r in busy), s.gc0 + 1e-6, max(r['g'] for r in busy)); s.assertLessEqual(max(r['tg'] for r in busy if r['tg'] is not None), s.gc0 + 1e-6); s.assertEqual(o[-1]['ph'], 'done'); c.model.phase = 'idle'
    def test_上げる高さが_z_enterに着くまで横に動かない(s):
        c = s.prep('', {2: 2.5}); ze = c.pl['z_enter']; s.assertLess(s.z_sunk, ze - 15)      # 20 mm 沈めた
        o = s.run_open(lambda r: r['ph'] == 'done', 30); up = [r for r in o if r['ph'] == 'up']; mv = [r for r in o if r['ph'] == 'move']
        s.assertTrue(up and mv); s.assertTrue(all(abs(r['cmo'][0]) < 1e-9 and abs(r['cmo'][1]) < 1e-9 for r in up), 'up の間に横・奥行きが動いた')
        s.assertAlmostEqual(up[-1]['z'], ze + 5.0, delta=4.0)      # (T85)余裕 5 mm。0.05 秒おきの記録なので、着く直前の行を見ることがある(delta 4 mm)
        s.assertTrue(all(r['z'] >= ze - 3.0 for r in mv)); s.assertTrue(any(abs(r['cmo'][1]) > 1e-4 for r in mv))      # (T82)横へは、上げきったあと
        s.assertAlmostEqual(o[-1]['cmo'][1] * 1000, 4.0, delta=.2); c.model.phase = 'idle'      # 2 回目の向き [0, 4]: 横 +4 mm
    def test_下ろす途中の当たりは次の向きへ(s):
        c = s.prep('[place]\nsearch_load_pct = 8.0\n', {1: -12.0, 2: 2.5}); o = s.run_open(lambda r: r['ph'] == 'done', 40)
        s.assertEqual(o[-1]['ph'], 'done', [r['ph'] for r in o][-5:]); s.assertEqual(c.rr['n'], 2); s.assertEqual(c.safe.state, 'MOVING')
        i1 = [r for r in o if r['ph'] == 'lower' and r['n'] == 1]; s.assertTrue(i1); s.assertNotIn('check', [r['ph'] for r in o if r['n'] == 1]); c.model.phase = 'idle'
    def test_下ろし直しの間place_pauseはhold(s):
        c = s.prep('', {2: 2.5}); o = s.run_open(lambda r: r['ph'] == 'done', 30); busy = [r for r in o if r['ph'] in SV.RR_BUSY]
        s.assertTrue(busy); s.assertEqual({r['pause'] for r in busy}, {'hold'}); s.assertNotEqual(o[-1]['pause'], 'hold'); c.model.phase = 'idle'
    def test_指令は着くが実際が数mm下にとどまってもupを抜ける(s):      # (T82b)143440 の 7 手目: 始めは棒の先に乗って実際が指令より 3.5 mm 上、上げたあとは重さで 3.1 mm 下(差 6.6 mm / 上げる量 39 mm)。直す前は up で 60 秒止まった
        c = s.prep('', {1: 2.5}, sink=-0.04, sag=lambda c: -0.0035 if c.rr['phase'] == 'idle' else 0.0031); ze = c.pl['z_enter']; o = s.run_open(lambda r: r['ph'] == 'done', 40)
        ph = [r['ph'] for r in o]; s.assertEqual(o[-1]['ph'], 'done', ph[-5:]); s.assertEqual(c.safe.state, 'MOVING'); seq = [p for i, p in enumerate(ph) if i == 0 or p != ph[i - 1]]; s.assertEqual([p for p in seq if p in ('up', 'lower', 'done')], ['up', 'lower', 'done'], seq)      # move・check は 1〜数周期で、0.05 秒おきの記録に出ないことがある
        up = [r for r in o if r['ph'] == 'up']; s.assertLess(len(up) * .05, 9.0); s.assertGreaterEqual(max(r['z'] for r in up), ze - 3.0)      # (T88)指令を z_enter + 5 mm まで上げる。実際は重さの下がりの分、そこより下で止まる
        c.model.phase = 'idle'
    def test_上がらなければ上げる量の8割未満でfail(s):      # sag が大きく、実際が 8 割まで上がらない → RR_UP_MAX 秒待って、理由つきで止まる(永久に待たない)
        c = s.prep('', {1: 2.5}, sink=-0.04, sag=lambda c: -0.0035 if c.rr['phase'] == 'idle' else 0.020); t0 = time.time(); o = s.run_open(lambda r: r['st'] == 'STOPPED', 40)
        s.assertEqual(o[-1]['st'], 'STOPPED'); s.assertIn('手が上がらない', c.safe.reason); s.assertIn('下ろし直し', c.safe.reason); s.assertLess(time.time() - t0, 15.0); s.assertNotIn('終わらない', c.safe.reason); s.assertEqual(c.pl.get('guard'), 'stop'); c.model.phase = 'idle'
    CAMCFG = '[place]\ncam_after_check = "off"\ncam_e_base_mm = {}\nrelease_retry_cam_sign = { "-60" = 0, "0" = -1, "60" = -1 }\n'      # 台座 0 の符号 −1(T87 の既定は 0。この試験は符号 −1 の式を調べる)      # 基準なし(生の e = Δ)。基準を使う試験は CAMBASE
    def lat_of(s, o):
        """下ろし直しの間の、横(cmo の dt)の mm の列"""
        return [r['cmo'][1] * 1000 for r in o]
    def test_画像のeが6ならdtは符号どおり6mm(s):      # look の間は横へ動かない
        for e, want in ((6.0, 6.0), (-6.0, -6.0)):      # 台座 0 の符号 −1(dt + で画像の左): dt = −(−1) × e = e
            c = s.prep(s.CAMCFG, {1: 2.5}, live=lambda c: e); o = s.run_open(lambda r: r['ph'] == 'done', 40); s.assertEqual(o[-1]['ph'], 'done', [r['ph'] for r in o][-4:])
            s.assertEqual((c.rr['e_src'], c.rr['n']), ('live', 1)); s.assertAlmostEqual(c.rr['e'], e, delta=.01); s.assertAlmostEqual(c.rr['dt_tot'], want, delta=.01); s.assertAlmostEqual(o[-1]['cmo'][1] * 1000, want, delta=.3)
            look = [r for r in o if r['ph'] == 'look']; s.assertTrue(look); s.assertTrue(all(abs(r['cmo'][1]) < 1e-9 for r in look), 'look の間に横へ動いた'); s.assertGreaterEqual(len(look) * .05, .6)      # 約 0.8 秒
            s.tearDown()
    def test_2回目は残りのeを足して合計8mm(s):      # 1 回目 e +6 → dt +6(着座せず)。そこで見ると残り +2 → 合計 +8
        c = s.prep(s.CAMCFG, {1: -2.0, 2: 2.5}, live=lambda c: 6.0 if c.rr['n'] == 1 else 2.0); o = s.run_open(lambda r: r['ph'] == 'done', 60)
        s.assertEqual(o[-1]['ph'], 'done', [r['ph'] for r in o][-4:]); s.assertEqual((c.rr['n'], c.rr['e_src']), (2, 'live')); s.assertAlmostEqual(c.rr['dt_tot'], 8.0, delta=.01); s.assertAlmostEqual(o[-1]['cmo'][1] * 1000, 8.0, delta=.3)
        l1 = [r for r in o if r['ph'] == 'lower' and r['n'] == 1]; s.assertAlmostEqual(l1[-1]['cmo'][1] * 1000, 6.0, delta=.3); c.model.phase = 'idle'
    def test_dtの合計は12mmで切る(s):
        c = s.prep(s.CAMCFG, {1: 2.5}, live=lambda c: 30.0); o = s.run_open(lambda r: r['ph'] == 'done', 40); s.assertAlmostEqual(c.rr['dt_tot'], 12.0, delta=.01); c.model.phase = 'idle'
    CAMBASE = '[place]\ncam_after_check = "off"\ncam_e_base_mm = { "1" = 22.6 }\nrelease_retry_cam_sign = { "-60" = 0, "0" = -1, "60" = -1 }\n'      # k = 1 の基準 +22.6(155320 の 7 手目と同じ値を、このテストの手 k = 1 に当てる)
    def test_基準の差で決める_右の台座の生のeは使わない(s):      # (T86)7 手目: e +4.1・基準 +22.6 → Δ −18.5 → dt = −(−1) × (−18.5) = −18.5 → 左へ 12 mm で切る(生の e なら +4.1 で右へ)
        c = s.prep(s.CAMBASE, {1: 2.5}, live=lambda c: 4.1); o = s.run_open(lambda r: r['ph'] == 'done', 40)
        s.assertEqual(o[-1]['ph'], 'done'); s.assertEqual(c.rr['e_src'], 'live'); s.assertAlmostEqual(c.rr['e'], -18.5, delta=.01); s.assertAlmostEqual(c.rr['dt_tot'], -12.0, delta=.01); s.assertAlmostEqual(o[-1]['cmo'][1] * 1000, -12.0, delta=.3); c.model.phase = 'idle'
    def test_基準の差が2mm未満なら今の並び(s):      # 3 手目の形: 待つ間の e −5.8・基準 −6.5 → Δ +0.7。生の e なら 5.8 mm ずらしてしまう
        c = s.prep('[place]\ncam_after_check = "off"\ncam_e_base_mm = { "1" = -6.5 }\nrelease_retry_cam_sign = { "-60" = 0, "0" = -1, "60" = -1 }\n', {1: 2.5}, live=lambda c: -5.8); o = s.run_open(lambda r: r['ph'] == 'done', 40)
        s.assertEqual(c.rr['e_src'], 'default'); s.assertAlmostEqual(c.rr['dt_tot'], 0.0); c.model.phase = 'idle'
    def test_待つ間のeも基準の差(s):
        c = s.prep(s.CAMBASE, {1: 2.5}, live=lambda c: None, hover=4.1); o = s.run_open(lambda r: r['ph'] == 'done', 40)
        s.assertEqual((c.rr['e_src']), 'hover'); s.assertAlmostEqual(c.rr['e'], -18.5, delta=.01); s.assertAlmostEqual(c.rr['dt_tot'], -12.0, delta=.01); c.model.phase = 'idle'
    def test_真ん中の台座は既定で下ろし直しに画像を使わない(s):      # (T87)台座 0 の符号は 0(横と奥行きが画像の同じ向きに効く)。画像の e があっても look を通らず、並び([0,0]、[0,4])
        c = s.prep('[place]\ncam_after_check = "off"\ncam_e_base_mm = {}\n', {1: -2.0, 2: 2.5}, live=lambda c: 6.0); o = s.run_open(lambda r: r['ph'] == 'done', 60)
        s.assertEqual(o[-1]['ph'], 'done'); s.assertEqual(c.rr['e_src'], 'default'); s.assertNotIn('look', [r['ph'] for r in o]); s.assertAlmostEqual(c.rr['dt_tot'], 4.0, delta=.01); c.model.phase = 'idle'
    def test_画像の値が無ければ待つ間のeを使う(s):
        c = s.prep(s.CAMCFG, {1: 2.5}, live=lambda c: None, hover=5.0); o = s.run_open(lambda r: r['ph'] == 'done', 40)
        s.assertEqual(o[-1]['ph'], 'done'); s.assertEqual((c.rr['e_src'], c.rr['e']), ('hover', 5.0)); s.assertAlmostEqual(c.rr['dt_tot'], 5.0, delta=.01); c.model.phase = 'idle'
    def test_古い値は使わない(s):      # 画像の古さ 0.5 秒(> 0.3)の値だけ → live にならず、待つ間の e
        c = s.prep(s.CAMCFG, {1: 2.5}, live=None, hover=-4.0); c.dir = '/nonexistent'
        def feeder():
            while not s.stop_f and s.c is c: c.ca['wlog'].append((time.time(), 0.5, 9.0)); del c.ca['wlog'][:-60]; time.sleep(.04)
        threading.Thread(target=feeder, daemon=True).start(); o = s.run_open(lambda r: r['ph'] == 'done', 40); s.assertEqual((c.rr['e_src'], c.rr['e']), ('hover', -4.0)); s.assertAlmostEqual(c.rr['dt_tot'], -4.0, delta=.01); c.model.phase = 'idle'
    def test_どれも無ければ今までの並び(s):
        c = s.prep(s.CAMCFG, {1: -2.0, 2: 2.5}, live=lambda c: None); o = s.run_open(lambda r: r['ph'] == 'done', 60)
        s.assertEqual(o[-1]['ph'], 'done'); s.assertEqual((c.rr['e_src'], c.rr['n']), ('default', 2)); s.assertAlmostEqual(c.rr['dt_tot'], 4.0, delta=.01); l1 = [r for r in o if r['ph'] == 'lower' and r['n'] == 1]; s.assertAlmostEqual(l1[-1]['cmo'][1], 0.0, delta=1e-4); c.model.phase = 'idle'
    def test_T105_手ごとの並びがあれば画像を使わず奥行きを手前へ(s):      # 7 手目の形を手 1 に当てる: 画像の e +6(符号 −1 なら横に 6 mm)があっても、横は 0、奥行きを 1 回目 −5・2 回目 −10 mm
        c = s.prep(s.CAMCFG + 'release_retry_dirs_by_k = { "1" = [[-5, 0], [-10, 0]] }\n', {1: -2.0, 2: 2.5}, live=lambda c: 6.0, hover=6.0); o = s.run_open(lambda r: r['ph'] == 'done', 60)
        s.assertEqual(o[-1]['ph'], 'done', [r['ph'] for r in o][-4:]); s.assertEqual((c.rr['e_src'], c.rr['n']), ('default', 2)); s.assertNotIn('look', [r['ph'] for r in o])
        l1 = [r for r in o if r['ph'] == 'lower' and r['n'] == 1]; l2 = [r for r in o if r['ph'] == 'lower' and r['n'] == 2]
        s.assertAlmostEqual(l1[-1]['cmo'][0] * 1000, -5.0, delta=.3); s.assertAlmostEqual(l2[-1]['cmo'][0] * 1000, -10.0, delta=.3); s.assertTrue(all(abs(r['cmo'][1]) < 1e-6 for r in o)); c.model.phase = 'idle'
    def test_T105_手ごとの並びの範囲(s):
        for bad in ('{ "8" = [[-5, 0]] }', '{ "7" = [[-13, 0]] }', '{ "7" = [] }', '{ "7" = [[-5, 0], [-5, 0], [-5, 0], [-5, 0]] }', '{ "x" = [[-5, 0]] }'):
            with s.assertRaises(ValueError): s.prep(s.CAMCFG + f'release_retry_dirs_by_k = {bad}\n', {1: 2.5}, live=lambda c: None)
            s.tearDown()
    def test_eが2mm未満なら使わない(s):
        c = s.prep(s.CAMCFG, {1: 2.5}, live=lambda c: 1.5); o = s.run_open(lambda r: r['ph'] == 'done', 40); s.assertEqual(c.rr['e_src'], 'default'); s.assertAlmostEqual(c.rr['dt_tot'], 0.0); c.model.phase = 'idle'
    def test_符号0の台座と切った設定は今までの並び(s):
        for cfg in ('[place]\ncam_after_check = "off"\ncam_e_base_mm = {}\nrelease_retry_cam_sign = { "-60" = 0, "0" = 0, "60" = -1 }\n', '[place]\ncam_after_check = "off"\ncam_e_base_mm = {}\nrelease_retry_cam = false\n'):
            c = s.prep(cfg, {1: 2.5}, live=lambda c: 6.0, hover=6.0); o = s.run_open(lambda r: r['ph'] == 'done', 40); s.assertEqual(o[-1]['ph'], 'done'); s.assertEqual(c.rr['e_src'], 'default'); s.assertAlmostEqual(c.rr['dt_tot'], 0.0)
            s.assertNotIn('look', [r['ph'] for r in o]); s.tearDown()
    def test_重さの下がり9mmでもupを抜ける(s):      # (T85)始め 3.5 mm 上、上げたあと 5.5 mm 下(差 9 mm / 上げる量 40 mm 余り)。z_enter − 10 mm 以内か、上げた量 6 割で進む
        c = s.prep('', {1: 2.5}, sink=-0.04, sag=lambda c: -0.0035 if c.rr['phase'] == 'idle' else 0.0055); o = s.run_open(lambda r: r['ph'] == 'done', 40); ph = [r['ph'] for r in o]
        s.assertEqual(o[-1]['ph'], 'done', ph[-5:]); s.assertEqual(c.safe.state, 'MOVING'); s.assertLess(len([p for p in ph if p == 'up']) * .05, 9.0); c.model.phase = 'idle'
    def test_重さの下がり14mmは上げる量の8割に届かないが_z_enterの10mm以内で抜ける(s):      # (T85)始め 3.5 mm 上、上げたあと 10.5 mm 下(差 14 mm)。上げ量 約 45 mm(余裕 5 mm 込み)のうち 約 31 mm = 77 %(< 80 %)。T82b の線(80 %)では 5 秒で止まった形
        c = s.prep('', {1: 2.5}, sink=-0.04, sag=lambda c: -0.0035 if c.rr['phase'] == 'idle' else 0.0105); o = s.run_open(lambda r: r['ph'] == 'done', 40); ph = [r['ph'] for r in o]
        s.assertEqual(o[-1]['ph'], 'done', ph[-5:]); s.assertEqual(c.safe.state, 'MOVING'); c.model.phase = 'idle'
    def test_既定と範囲(s):
        s.mk('', s.LO); pl = s.c.cfg['place']; s.assertEqual(pl['release_retry_max'], 2); s.assertEqual(pl['release_retry_dirs_mm'], [[0, 0], [0, 4], [0, -4]]); s.assertIs(pl['release_retry_cam'], True); s.assertEqual(pl['release_retry_cam_sign'], {'-60': 0, '0': 0, '60': -1})
        for k, v in (('release_retry_max', 4), ('release_retry_max', -1), ('release_retry_max', 1.5), ('release_retry_max', 'true'), ('release_retry_max', 'x'), ('release_retry_dirs_mm', '[[0, 13]]'), ('release_retry_dirs_mm', '[[0, 1, 2]]'), ('release_retry_dirs_mm', '[[0, 0], [0, 1], [0, 2], [0, 3]]'), ('release_retry_dirs_mm', '"x"'), ('release_retry_cam', '1'), ('release_retry_cam', '"x"'), ('release_retry_cam_sign', '{ "0" = 1 }'), ('release_retry_cam_sign', '{ "-60" = 2, "0" = 1, "60" = 1 }'), ('release_retry_cam_sign', '{ "-60" = true, "0" = 1, "60" = 1 }'), ('release_retry_cam_sign', '3')):
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(TS.ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write(f'[place]\n{k} = {v}\n')
            with s.assertRaises(ValueError, msg=(k, v)): SV.Controller(TS.MockArm(), kit, record=False)
            shutil.rmtree(kit)
        for k, v in (('release_retry_max', 0), ('release_retry_max', 3), ('release_retry_dirs_mm', '[]'), ('release_retry_dirs_mm', '[[12, -12]]'), ('release_retry_cam', 'false'), ('release_retry_cam_sign', '{ "-60" = -1, "0" = 0, "60" = 1 }')):
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(TS.ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write(f'[place]\n{k} = {v}\n'); SV.Controller(TS.MockArm(), kit, record=False).close(); shutil.rmtree(kit)
    def test_向きが空なら下ろし直さず止まる(s):
        c = s.prep('[place]\nrelease_retry_dirs_mm = []\n', {}); o = s.run_open(lambda r: r['st'] == 'STOPPED', 5); s.assertEqual(o[-1]['st'], 'STOPPED'); s.assertNotIn('下ろし直し', c.safe.reason); c.model.phase = 'idle'
    def test_上げる量が大きくても書ける_cmoは使わない(s):      # (T88)手先が低い手(上げ 100 mm 超)でも、up() の拒否(65°)・cmo の高さの足しなしで、指令の関節の垂直の道で上げ下げする。cmo は横だけ
        c = s.prep('', {1: 2.5}); c.pl['z_enter'] += 100.0; b2 = c.cmo[2]; o = s.run_open(lambda r: r['ph'] == 'done', 60)
        s.assertEqual(o[-1]['ph'], 'done', [r['ph'] for r in o][-5:]); s.assertEqual(c.safe.state, 'MOVING'); s.assertEqual(c.err, ''); s.assertLess(max(abs(r['cmo'][2] - b2) for r in o), 1e-9)      # cmo の高さは動かない
        s.assertEqual(c.up_lim, SV.UP_LIM); s.assertGreater(max(r['z'] for r in o) - min(r['z'] for r in o), 90.0)      # 手先は 100 mm 近く上がった
        s.assertTrue(all(r['place'] for r in o if r['ph'] in SV.RR_BUSY), '上げる間に place が消えた'); c.model.phase = 'idle'
    def test_手先が低い姿勢から上げて_ずらして_下ろす(s):      # (T88)20:03:47 の 4 手目(手先 67 mm)・19:59:25 の 5 手目(61 mm)の形。上げ 130 mm 超。cmo だと 65° 超で始められない / 123 mm で追従が切れた
        LOW = [0.0, 33.4, 46.3, -52.0, 92.9, 10.0]; z0 = lift.hand_z(LOW) * 1000; s.assertLess(z0, 80.0); s.LO = LOW
        c = s.prep(s.CAMCFG, {1: 2.5}, live=lambda c: 6.0); c.pl['z_enter'] = 190.0; b2 = c.cmo[2]; zs = []
        o = s.run_open(lambda r: r['ph'] == 'done', 90); s.assertEqual(o[-1]['ph'], 'done', ([r['ph'] for r in o][-4:], c.safe.reason)); s.assertEqual(c.err, ''); s.assertNotEqual(c.safe.state, 'STOPPED')
        s.assertGreater(max(r['z'] for r in o) - min(r['z'] for r in o), 100.0); s.assertLess(max(abs(r['cmo'][2] - b2) for r in o), 1e-9); s.assertAlmostEqual(c.rr['dt_tot'], 6.0, delta=.01)
        s.assertEqual(c.up_lim, SV.UP_LIM); c.model.phase = 'idle'
    def test_上げ下げの関節の速さと追従(s):      # (T88)指令の関節の 1 周期の動きは release_retry_joint_rate_deg_s / hz 以下、指令 − 実際 は 4° の内(follow_err 20° の十分内側)
        c = s.prep('', {1: 2.5}); c.pl['z_enter'] += 100.0; steps = []; track = [0.0]; w0 = s.arm.write; last = [None]
        def w(deg):
            if c.rr['phase'] == 'up':
                if last[0] is not None: steps.append(max(abs(a - b) for a, b in zip(deg[:5], last[0][:5])))
                last[0] = list(deg)
                if c.present is not None: track[0] = max(track[0], max(abs(a - b) for a, b in zip(c.safe.cmd[:5], c.present[:5])))
            else: last[0] = None
            w0(deg)
        s.arm.write = w; o = s.run_open(lambda r: r['ph'] == 'done', 60); s.assertEqual(o[-1]['ph'], 'done'); lim = c.release_retry_joint_rate / c.hz
        s.assertGreater(len(steps), 100); s.assertLess(max(steps), lim * 1.1 + 0.02, (max(steps), lim)); s.assertGreater(sorted(steps)[len(steps) // 2], lim * 0.7)      # 上限の近くで動く
        s.assertLess(track[0], 4.0, track); c.model.phase = 'idle'
    def test_上げる間は追従の止まりを掛けない(s):      # (T88)上げる間(up・look・move)だけ place_follow_deg を 0.05° にしても(up・look だけ。次の move も除く)、当たりにしない(上げる向きの遅れは当たりでない)
        c = s.prep('', {1: 2.5}); c.pl['z_enter'] += 60.0; c.stop_mon = False
        def mon():
            while not c.stop_mon: c.safe.cfg.place_follow_deg = 0.05 if c.rr['phase'] in ('up', 'look') else 0.0; time.sleep(.01)
        th = threading.Thread(target=mon, daemon=True); th.start(); o = s.run_open(lambda r: r['st'] == 'STOPPED' or r['ph'] == 'done', 40); c.stop_mon = True
        s.assertEqual(o[-1]['ph'], 'done', (o[-1], c.safe.reason)); s.assertNotEqual(o[-1]['st'], 'STOPPED'); c.model.phase = 'idle'
    def test_上げた先で横のずらしが0に戻されない(s):      # (T88)見かけの高さが Z_CLEAR を越える高さ(上げ 100 mm)で、閉じる前の寄せが cmo を 0 へ戻さない
        c = s.prep(s.CAMCFG, {1: 2.5}, live=lambda c: 6.0); c.pl['z_enter'] += 100.0; zs = []; ms = []; c._stage = lambda: 'hold'      # 実機では stage があり、閉じる前の寄せの idle が動く(模擬は stage なし)
        t0 = time.time(); qq = list(s.LO[:5]) + [s.gc0 + 20.0]
        while time.time() - t0 < 40:
            s.hdrive(qq, .05); zs.append((c.rr['phase'], lift.hand_z(c.present))) if c.present else None; ms.append((c.rr['phase'], c.cmo[1] * 1000))
            if c.rr['phase'] == 'lower': break
        mvz = [z for ph, z in zs if ph == 'move']; s.assertTrue(mvz); s.assertGreater(min(mvz), lift.Z_CLEAR, '上で横へずらす間に、手先(見かけ)が下がった = cmo が 0 へ戻された'); lo = [m for ph, m in ms if ph == 'lower']; s.assertAlmostEqual(lo[-1], 6.0, delta=.3); c.model.phase = 'idle'
    def test_上げる量が大きすぎれば下ろし直さずT79と同じに止まる(s):
        c = s.prep('', {1: 2.5}); c.pl['z_enter'] += 400.0; o = s.run_open(lambda r: r['st'] == 'STOPPED', 5)
        s.assertEqual(o[-1]['st'], 'STOPPED'); s.assertIn('放す前の確かめ', c.safe.reason); s.assertIn('大きすぎる', c.safe.reason); s.assertEqual(c.rr['phase'], 'idle'); s.assertEqual(c.up_lim, SV.UP_LIM); s.assertLessEqual(c.safe.cmd[5], s.gc0); c.model.phase = 'idle'
    def test_motorcsvの列(s):
        import csv; s.kit = tempfile.mkdtemp(); os.mkdir(s.kit + '/config'); shutil.copy(TS.ROOT + '/config/common.toml', s.kit + '/config/'); open(s.kit + '/config/local.toml', 'w').write('')
        s.arm = TSR.StandArm(start=s.LO); s.arm.load_off = True; s.arm.ld_free = 3.0; s.arm.floor = -1e4; s.c = SV.Controller(s.arm, s.kit, record=True); time.sleep(.2); s.c.post('/v1/torque', {'on': True}); time.sleep(.1); s.run_()
        s.c.pl = dict(key=(s.c.model.t0, 0), checked=True, entered=True, hold_end=0.0, place=False); s.drive(s.LO, 1.0); s.gc0 = s.c.pl['gc0']; tel = s.arm.telemetry
        def f(): d = tel(); d['load'] = [0, -3.0 if s.c.rr['phase'] == 'idle' else (2.5 if s.c.rr['phase'] in ('lower', 'check') else 0.5), 0, 0, 0, 0]; return d
        s.arm.telemetry = f; s.c.cmo[2] = -0.02; s.drive(s.LO, .6); s.run_open(lambda r: r['ph'] == 'done', 20); s.c.model.phase = 'idle'; s.c.f.flush()
        rows = list(csv.DictReader(open(os.path.join(s.c.dir, 'motor.csv'), encoding='utf-8'))); raw = list(csv.reader(open(os.path.join(s.c.dir, 'motor.csv'), encoding='utf-8')))
        h = list(rows[0]); i = h.index('retry_phase'); s.assertEqual(h[i:i + 3], ['retry_phase', 'retry_i', 'retry_m_pct']); s.assertEqual({len(r) for r in raw}, {121}); s.assertEqual(rows[0]['retry_phase'], 'idle')
        s.assertTrue({'up', 'move', 'lower', 'check', 'done'} <= {r['retry_phase'] for r in rows}); last = rows[-1]; s.assertEqual((last['retry_phase'], last['retry_i']), ('done', '1')); s.assertAlmostEqual(float(last['retry_m_pct']), 2.5, delta=.01); s.assertEqual(last['release_guard'], 'retry')
if __name__ == '__main__': unittest.main()
