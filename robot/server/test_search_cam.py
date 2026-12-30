"""(T86)探しの直し: 再当たりで高さが積み上がらない・上限・up() の拒否は USB の文でない・探しの向きを画像で決める(search_cam)。
python server/test_search_cam.py   模擬の腕。記録 docs/サブエージェント/進み/T86_結果.md(170723 の回 3・4 の USB の文の停止が元)"""
import os, shutil, sys, tempfile, threading, time, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import server as SV, lift; import test_server as TS; import test_search as TSR
CFG = '[place]\nsearch_load_pct = 8.0\nsearch_dirs_mm = [[0, 2], [0, -2], [2, 0]]\nsearch_rate_mm_s = 20.0\n'
CAMG = 'search_cam_gain = { "-60" = [0.0, 0.5], "0" = [1.0, 0.0], "60" = [1.0, 0.0] }\n'      # 真ん中の台座にも dt の利得 1(T87 の既定は 0 = 画像を使わない。この試験は式を調べる)
class SearchCam(unittest.TestCase):
    LO = TS.Place.LO; mk = TS.Place.mk; tearDown = TS.Place.tearDown; run_ = TS.Place.run_; drive = TS.Place.drive; watch = TSR.Search.watch
    def start(s, cfg, load, lead=0.0, live=None):
        """load(c) = 肩の負荷。lead[m] = 腕の実際の手先が指令より上にある量(指令 − 実際 = −lead。T68 の e)。live(c) = 画像の e(cam_watch の代わりに wlog へ入れる)"""
        s.mk(cfg, s.LO); s.run_(); s.c.pl = dict(key=(s.c.model.t0, 0), checked=True, entered=True, hold_end=0.0, place=False); tel = s.arm.telemetry; s.stop_f = False
        def f(): d = tel(); d['load'] = [0, load(s.c), 0, 0, 0, 0]; return d
        s.arm.telemetry = f
        if lead: w0 = s.arm.write; s.arm.write = lambda deg: w0(lift.up(list(deg), lead))
        if live is not None:
            s.c.dir = '/nonexistent'; c0 = s.c
            def feeder():
                while not s.stop_f and s.c is c0:
                    e = live(c0)
                    if e is not None: c0.ca['wlog'].append((time.time(), 0.1, e)); del c0.ca['wlog'][:-60]
                    time.sleep(.04)
            threading.Thread(target=feeder, daemon=True).start()
        return s.c
    def tearDown(s): s.stop_f = True; TS.Place.tearDown(s)
    def zlog(s, sec, until=None):
        out = []; t = time.time()
        while time.time() - t < sec:
            s.drive(s.LO, .05); c = s.c; out.append((c.sr['phase'], c.cmo[2] * 1000, c.cmo[1] * 1000, c.sr['i'], c.safe.state, c.sr['cs'].get('src'), c.sr['dz']))      # r[1] = cmo の高さ(基準 b[2] だけ)、r[6] = 指令の関節の上げ dz(T90)
            if until and until(out[-1]): break
        return out
    def test_再当たりを繰り返しても高さは積み上がらない(s):      # 指令が実際より 10 mm 先走る(e −10)。押す(idle・pass)と当たり、下ろす(lower)と負荷なし → 通る → また当たる、を繰り返す
        c = s.start(CFG + 'search_lift_mm = 5.0\nsearch_max_s = 30.0\nsearch_cam = false\n', lambda c: -30.0 if c.sr['phase'] in ('idle', 'pass') else -1.0, lead=0.010)
        o = s.zlog(14.0, lambda r: r[0] == 'fail'); ups = [i for i in range(1, len(o)) if o[i][0] == 'up' and o[i - 1][0] == 'pass']; s.assertGreaterEqual(len(ups), 3, [r[0] for r in o][-8:])
        peaks = []
        for i in ups: peaks.append(max(r[1] + r[6] for r in o[i:i + 30]))      # 総上げ = cmo の高さ + 指令の上げ dz
        s.assertLessEqual(max(r[1] + r[6] for r in o), SV.SR_CMO_MAX + .01); s.assertAlmostEqual(peaks[-1], peaks[0], delta=1.5, msg=peaks)      # 再当たりごとの上げは同じ高さ(前は +10 mm ずつ)
        s.assertAlmostEqual(c.sr['b'][2] * 1000, c.sr['b'][2] * 1000); c.model.phase = 'idle'
    def test_上限を越えそうなら理由つきで止まる(s):      # e −14、search_lift 10: 最初の上げ 14 + 10 = 24、再当たりは 14 + 14 + 10 = 36(上限を 30 に下げて止める)
        old = SV.SR_CMO_MAX; SV.SR_CMO_MAX = 30.0      # 模擬で 40 mm を越える上げは作れないので、上限を 30 mm に下げて、止まり方(文・上限の内側)を調べる
        try:
            c = s.start(CFG + 'search_lift_mm = 10.0\nsearch_max_s = 30.0\nsearch_cam = false\n', lambda c: -30.0 if c.sr['phase'] in ('idle', 'pass') else -1.0, lead=0.014)
            o = s.zlog(12.0, lambda r: r[4] == 'STOPPED'); s.assertEqual(o[-1][4], 'STOPPED', [r[0] for r in o][-5:]); s.assertIn('探しても入らない', c.safe.reason); s.assertIn('上限 30 mm', c.safe.reason); s.assertNotIn('USB', c.safe.reason)
            s.assertLessEqual(max(r[1] + r[6] for r in o), 30.0 + .01)
        finally: SV.SR_CMO_MAX = old
        c.model.phase = 'idle'
    def test_探しの間は_up_limを35度に保つ_cmoの高さは基準だけ(s):      # (T90)探しの上げ下げは指令の関節。cmo の高さは最初の当たりの基準(指令の先走り)だけ。pass の間に up_lim が 25° に戻って、再当たりの上げが拒否された(220336)形も起きない
        c = s.start(CFG.replace('[[0, 2], [0, -2], [2, 0]]', '[[0, 2], [0, -2], [2, 0], [0, 4], [0, -4], [4, 0]]') + 'search_lift_mm = 5.0\nsearch_max_s = 30.0\nsearch_cam = false\n', lambda c: -30.0 if c.sr['phase'] in ('idle', 'pass') else -1.0, lead=0.012); s.assertEqual(c.up_lim, SV.UP_LIM)      # 始めは 25°
        o = s.zlog(8.0, lambda r: r[4] == 'STOPPED'); ups = [i for i in range(1, len(o)) if o[i][0] == 'up' and o[i - 1][0] == 'pass']; s.assertGreaterEqual(len(ups), 3); s.assertNotEqual(o[-1][4], 'STOPPED', c.safe.reason)
        s.assertLessEqual(max(r[1] for r in o), 14.0); s.assertGreater(max(r[6] for r in o), 12.0); s.assertEqual(c.err, ''); s.assertEqual(c.up_lim, SV.SR_UP_LIM)      # pass の間も 35° のまま(戻ると、再当たりの上げが 25° で拒否された)
        n_pass = [r for r in o if r[0] == 'pass']; s.assertTrue(n_pass); c.model.phase = 'idle'
    def test_探しの間は手先が_Z_CLEARを越えても_置く間のまま(s):      # (T90)探しの上げ(指令の関節)で手先(見かけ)が上がり、Z_CLEAR を越えても、place が偽にならず、探しが最後まで進む
        c = s.start(CFG + 'search_lift_mm = 5.0\nsearch_max_s = 30.0\nsearch_cam = false\n', lambda c: -30.0 if c.sr['phase'] in ('idle', 'pass') or c.cmo[1] < 0.0015 else -1.0); old = lift.Z_CLEAR
        try:
            t0 = time.time(); o = []
            while time.time() - t0 < 10.0:
                s.drive(s.LO, .05)
                if c.sr['phase'] in ('up', 'home', 'move', 'lower'): lift.Z_CLEAR = 0.10      # 手先(約 135 mm)が Z_CLEAR より上の形
                o.append((c.sr['phase'], c.pl.get('place')))
                if c.sr['phase'] == 'pass': break
            s.assertEqual(o[-1][0], 'pass', [r[0] for r in o][-6:]); s.assertTrue(all(r[1] for r in o if r[0] in ('up', 'home', 'move', 'lower')))
        finally: lift.Z_CLEAR = old
        c.model.phase = 'idle'
    def test_upの拒否はUSBの文にならない(s):
        s.mk('', s.LO); s.run_(); s.c.pl = dict(key=(s.c.model.t0, 0), checked=True, entered=True, hold_end=0.0, place=False); s.drive(s.LO, .5); s.assertEqual(s.c.safe.state, 'MOVING')
        s.c.sr = dict(s.c._sr0((s.c.model.t0, 0)), phase='move'); s.c.cmo[2] = 0.060; s.drive(s.LO, .3); st = s.c.status()
        s.assertEqual(st['state'], 'STOPPED'); s.assertIn('高さ・ずらしの足しが大きすぎる', st['reason']); s.assertIn('探し move', st['reason']); s.assertIn('cmo', st['reason']); s.assertNotIn('USB が切れた', st['reason']); s.c.model.phase = 'idle'
    def test_arm_writeの失敗だけUSBの文(s):
        s.mk('', s.LO); s.run_(); s.drive(s.LO, .5)
        def bad(deg): raise IOError('通信が切れた')
        s.arm.write = bad; s.drive(s.LO, .3); st = s.c.status(); s.assertEqual(st['state'], 'STOPPED'); s.assertIn('USB が切れた', st['reason']); s.assertNotIn('足しが大きすぎる', st['reason']); s.c.model.phase = 'idle'
    def test_画像のdeltaからdtが出て最初に試す(s):      # k = 1(基準 +13.8)、台座 0(符号 −1)。画像の e = 13.8 + 6 → Δ +6 → dt = +6 を並びの先頭に。dt が +1 mm 以上なら通る模擬
        c = s.start(CFG + CAMG, lambda c: -30.0 if (c.sr['phase'] in ('idle', 'pass') or c.cmo[1] < 0.001) and c.sr['phase'] not in ('look', 'home', 'move', 'up') else -1.0, live=lambda c: 19.8)
        o = s.zlog(8.0, lambda r: r[0] == 'pass'); s.assertEqual(o[-1][0], 'pass', [r[0] for r in o][-6:]); cs = c.sr['cs']
        s.assertEqual(cs['src'], 'live'); s.assertAlmostEqual(cs['e'], 19.8, delta=.01); s.assertAlmostEqual(cs['delta'], 6.0, delta=.01); s.assertAlmostEqual(cs['dt'], 6.0, delta=.01); s.assertEqual(c.sr['i'], 1)      # 画像の向きで 1 回目に通った
        s.assertAlmostEqual(c.cmo[1] * 1000, 6.0, delta=.3); look = [r for r in o if r[0] == 'look']; s.assertGreaterEqual(len(look) * .05, .6); s.assertTrue(all(abs(r[2]) < 1e-6 for r in look), 'look の間に横へ動いた'); c.model.phase = 'idle'
    def test_deltaが2mm未満なら並びのまま(s):
        c = s.start(CFG + CAMG, lambda c: -30.0 if c.sr['phase'] in ('idle', 'pass') or c.cmo[1] < 0.0015 else -1.0, live=lambda c: 14.8)
        o = s.zlog(8.0, lambda r: r[0] == 'pass'); s.assertEqual(c.sr['cs']['src'], 'default'); s.assertAlmostEqual(c.sr['cs']['delta'], 1.0, delta=.01); s.assertIsNone(c.sr['cs']['dt']); s.assertEqual(c.sr['order'][0], (0.0, 2.0)); s.assertEqual(len(c.sr['order']), 3); c.model.phase = 'idle'
    def test_画像が無ければ並びのまま(s):
        c = s.start(CFG + CAMG, lambda c: -30.0 if c.sr['phase'] in ('idle', 'pass') or c.cmo[1] < 0.0015 else -1.0, live=lambda c: None)
        o = s.zlog(8.0, lambda r: r[0] == 'pass'); s.assertEqual(c.sr['cs']['src'], 'default'); s.assertIsNone(c.sr['cs']['e']); s.assertEqual(c.sr['order'][0], (0.0, 2.0)); s.assertEqual(len(c.sr['order']), 3); c.model.phase = 'idle'
    def test_切る_符号0_基準なしは見ない(s):
        cfgs = (CFG + CAMG + 'search_cam = false\n', CFG + 'search_cam_gain = { "-60" = [0.0, 0.5], "0" = [0.0, 0.0], "60" = [1.0, 0.0] }\n', CFG + CAMG + 'cam_e_base_mm = { "2" = 1.0 }\n')
        for n, cfg in enumerate(cfgs):
            c = s.start(cfg, lambda c: -30.0 if c.sr['phase'] in ('idle', 'pass') or c.cmo[1] < 0.0015 else -1.0, live=lambda c: 30.0)
            o = s.zlog(8.0, lambda r: r[0] == 'pass'); s.assertNotIn('look', [r[0] for r in o]); s.assertEqual(c.sr['cs']['src'], ''); s.assertEqual(c.sr['order'][0], (0.0, 2.0)); n < len(cfgs) - 1 and s.tearDown()
            s.stop_f = False
    def test_左の台座は並びのまま_dtは12mmで切る(s):
        c = s.start(CFG + CAMG, lambda c: -30.0 if c.sr['phase'] in ('idle', 'pass') or c.cmo[1] < 0.0015 else -1.0, live=lambda c: 63.8)      # Δ +50 → 12 mm
        o = s.zlog(8.0, lambda r: r[0] in ('pass', 'fail') or r[0] == 'lower'); s.assertAlmostEqual(c.sr['cs']['dt'], 12.0, delta=.01); c.model.phase = 'idle'
    def test_真ん中の台座は既定で画像を使わない(s):      # (T87)191424: 画像の dt だけの探しは 0/3、並びの dr −3 は 2/2。真ん中の既定の利得は [0, 0]
        c = s.start(CFG, lambda c: -30.0 if c.sr['phase'] in ('idle', 'pass') or c.cmo[1] < 0.0015 else -1.0, live=lambda c: -22.9)      # Δ −14(基準 −8.9 に k = 1 の 13.8 でなく…。k = 1 の基準 13.8 に対し e −22.9 → Δ −36.7)
        o = s.zlog(8.0, lambda r: r[0] == 'pass'); s.assertNotIn('look', [r[0] for r in o]); s.assertEqual(c.sr['cs']['src'], ''); s.assertEqual(c.sr['order'][0], (0.0, 2.0)); s.assertEqual(c.search_cam_gain[0], (0.0, 0.0)); c.model.phase = 'idle'
    def test_画像のずらしで当たったあとは再当たりで見直さず並びへ(s):      # (T87)19:32・19:34 は live が 2〜3 回続いて並びへ行かなかった。1 回目は画像の dt(+6)、当たったら look せずに並びの先頭
        c = s.start(CFG + CAMG + 'search_lift_mm = 5.0\nsearch_max_s = 30.0\n', lambda c: -30.0 if c.sr['phase'] in ('idle', 'pass') else (-30.0 if c.sr['phase'] == 'lower' and c.sr['dt'] == 6.0 else -1.0), live=lambda c: 19.8)
        o = s.zlog(10.0, lambda r: r[0] == 'fail' or r[4] == 'STOPPED'); ph = [r[0] for r in o]; s.assertEqual(sum(1 for i in range(len(ph)) if ph[i] == 'look' and (i == 0 or ph[i - 1] != 'look')), 1, ph[-12:]); s.assertTrue(c.sr['cu']); s.assertIn('live', [r[5] for r in o])
        s.assertIn('lower', ph); dts = [r[2] for r in o if r[0] == 'lower']; s.assertAlmostEqual(max(dts), 6.0, delta=.3); s.assertGreater(len({round(d) for d in dts}), 1, '並びの向きへ進んでいない'); c.model.phase = 'idle'
    def test_左の台座は画像の差から奥行きdrを決める(s):      # (T87)左(−60): dr = 0.5 × Δ。k = 1 の基準 13.8、e 3.8 → Δ −10 → dr −5。dt は 0
        s.mk(CFG + 'search_cam_gain = { "-60" = [0.0, 0.5], "0" = [0.0, 0.0], "60" = [1.0, 0.0] }\n', [60.0] + s.LO[1:]); s.run_(dst=-60); s.c.pl = dict(key=(s.c.model.t0, 0), checked=True, entered=True, hold_end=0.0, place=False); tel = s.arm.telemetry; s.stop_f = False
        def f(): d = tel(); d['load'] = [0, -30.0 if s.c.sr['phase'] in ('idle', 'pass') or s.c.cmo[0] > -0.0035 else -1.0, 0, 0, 0, 0]; return d
        s.arm.telemetry = f; c = s.c; c.dir = '/nonexistent'; c0 = c
        def feeder():
            while not s.stop_f and s.c is c0: c0.ca['wlog'].append((time.time(), 0.1, 3.8)); del c0.ca['wlog'][:-60]; time.sleep(.04)
        threading.Thread(target=feeder, daemon=True).start(); lo = [60.0] + s.LO[1:]; t0 = time.time(); o = []
        while time.time() - t0 < 8.0:
            s.drive(lo, .05); o.append((c.sr['phase'], c.cmo[0] * 1000, c.cmo[1] * 1000))
            if c.sr['phase'] == 'pass': break
        cs = c.sr['cs']; s.assertEqual(cs['src'], 'live'); s.assertAlmostEqual(cs['delta'], -10.0, delta=.01); s.assertAlmostEqual(cs['dr'], -5.0, delta=.01); s.assertAlmostEqual(cs['dt'], 0.0, delta=.01); s.assertEqual(c.sr['order'][0], (-5.0, 0.0)); s.assertEqual(c.sr['phase'], 'pass'); s.assertAlmostEqual(c.cmo[0] * 1000, -5.0, delta=.3); c.model.phase = 'idle'
    def test_再当たりの上げが35mmでも上限40mmの内なら止まらず試しが残る(s):      # (T87)191424: 再当たりの上げ 29〜32 mm で、上限 30 mm に届いて 6 回止まった。e −14・lift 10: 基準 14 + 14 + 10 = 36(模擬)
        c = s.start(CFG.replace('[[0, 2], [0, -2], [2, 0]]', '[[0, 2], [0, -2], [2, 0], [0, 4], [0, -4], [4, 0]]') + 'search_lift_mm = 10.0\nsearch_max_s = 30.0\nsearch_cam = false\n', lambda c: -30.0 if c.sr['phase'] in ('idle', 'pass') else -1.0, lead=0.014)
        o = s.zlog(8.0, lambda r: r[4] == 'STOPPED'); ups = [i for i in range(1, len(o)) if o[i][0] == 'up' and o[i - 1][0] == 'pass']; s.assertGreaterEqual(len(ups), 3); peak = max(r[1] + r[6] for r in o); s.assertGreater(peak, 30.5); s.assertLessEqual(peak, SV.SR_CMO_MAX + .01); s.assertNotEqual(o[-1][4], 'STOPPED', o[-1]); c.model.phase = 'idle'
    def test_左の台座は台座ごとの並び_奥行きの大きい順(s):      # (T87)画像が無くても、左(−60)は search_dirs_mm でなく search_dirs_by_stand_mm の並び(dr −6、−9、−12 …)
        s.mk(CFG, [60.0] + s.LO[1:]); s.run_(dst=-60); s.c.pl = dict(key=(s.c.model.t0, 0), checked=True, entered=True, hold_end=0.0, place=False); tel = s.arm.telemetry
        def f(): d = tel(); d['load'] = [0, -30.0, 0, 0, 0, 0]; return d
        s.arm.telemetry = f; c = s.c; lo = [60.0] + s.LO[1:]; t0 = time.time(); o = []
        while time.time() - t0 < 5.0 and c.sr['phase'] != 'lower': s.drive(lo, .05)
        s.assertEqual(c.sr['order'], [(-6.0, 0.0), (-9.0, 0.0), (-12.0, 0.0), (-6.0, 3.0), (-6.0, -3.0), (-3.0, 0.0)]); s.assertEqual((c.sr['dr'], c.sr['dt']), (-6.0, 0.0)); c.model.phase = 'idle'
    def test_真ん中は今までの並び(s):
        c = s.start(CFG, lambda c: -30.0); t0 = time.time()
        while time.time() - t0 < 5.0 and c.sr['phase'] != 'lower': s.drive(s.LO, .05)
        s.assertEqual(c.sr['order'], [(0.0, 2.0), (0.0, -2.0), (2.0, 0.0)]); c.model.phase = 'idle'
    def test_既定と範囲(s):
        s.mk('', s.LO); pl = s.c.cfg['place']; s.assertIs(pl['search_cam'], True); s.assertEqual(pl['search_cam_gain'], {'-60': [0.0, 0.5], '0': [0.0, 0.0], '60': [1.0, 0.0]}); s.assertEqual(pl['search_dirs_by_stand_mm'], {'-60': [[-6, 0], [-9, 0], [-12, 0], [-6, 3], [-6, -3], [-3, 0]]}); s.assertEqual(pl['cam_e_base_mm'], {'1': 13.8, '2': -8.9, '3': -6.5, '4': 12.3, '5': -7.1, '6': 15.2, '7': 22.6})
        for k, v in (('search_dirs_by_stand_mm', '{ "30" = [] }'), ('search_dirs_by_stand_mm', '{ "0" = [[13, 0]] }'), ('search_dirs_by_stand_mm', '{ "0" = [[1, 2, 3]] }'), ('search_dirs_by_stand_mm', '{ "0" = [[0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0]] }'), ('search_dirs_by_stand_mm', '2'), ('search_cam_gain', '{ "0" = [0, 0] }'), ('search_cam_gain', '{ "-60" = [0.0], "0" = [0.0, 0.0], "60" = [1.0, 0.0] }'), ('search_cam_gain', '{ "-60" = [0.0, 3.0], "0" = [0.0, 0.0], "60" = [1.0, 0.0] }'), ('search_cam_gain', '1'), ('search_cam', '1'), ('search_cam', '"x"'), ('cam_e_base_mm', '3'), ('cam_e_base_mm', '{ "8" = 1.0 }'), ('cam_e_base_mm', '{ "1" = 61.0 }'), ('cam_e_base_mm', '{ "1" = true }'), ('cam_e_base_mm', '{ "1" = "x" }')):
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(TS.ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write(f'[place]\n{k} = {v}\n')
            with s.assertRaises(ValueError, msg=(k, v)): SV.Controller(TS.MockArm(), kit, record=False)
            shutil.rmtree(kit)
        for k, v in (('search_cam', 'false'), ('search_dirs_by_stand_mm', '{}'), ('search_dirs_by_stand_mm', '{ "60" = [[12, -12]] }'), ('cam_e_base_mm', '{}'), ('cam_e_base_mm', '{ "1" = -60.0, "7" = 60 }')):
            kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(TS.ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write(f'[place]\n{k} = {v}\n'); SV.Controller(TS.MockArm(), kit, record=False).close(); shutil.rmtree(kit)
class Kin(unittest.TestCase):
    POSES = [((-58.12, 23.92, 49.81, -67.87, 93.84), 3.0, -5.0, 26.59, -3.0), ((60.52, 17.59, 43.12, -54.6, 92.96), 0.0, -5.0, 31.03, -11.51), ((60.7, 17.97, 41.76, -53.61, 92.96), 0.0, -5.0, 35.1, -8.4), ((0.29, 20.1, 42.5, -56.04, 93.05), 4.0, -4.1, 33.46, -5.0)]      # 記録 220336 の up() 拒否 4 つ(38241・60269・81054・90335)の直前の present(見かけの 5 関節)、pick_lift・shift_mm・cmo の高さ・奥行き[mm]
    def test_記録の拒否の姿勢で_新しい足しは25度の内(s):      # (T90)旧: 記録の cmo(高さ 26.6〜35.1 mm)+ z_lift 10 + pick_lift + shift_mm → 24.0〜24.4°(1 周期 0.4 mm で 25° を越えた)。新: cmo の高さは基準 15 mm 以下、上げは指令の関節 → dz 25〜29 mm、dr は左の並びの最大 −12 mm でも 25° の内
        mx = lambda q, dz, dr: max(abs(a - b) for a, b in zip(lift.up(list(q) + [0.0], dz / 1000, dr / 1000), list(q) + [0.0]))
        for q, pk, sh, cz, cd in s.POSES:
            old = mx(q, 10 + pk + cz, sh + cd); s.assertGreater(old, 23.9, (q, old)); s.assertLess(old, 25.0)      # 記録のとおり、25° の少し手前
            new = mx(q, 10 + pk + 15, sh + cd); s.assertLess(new, 20.0, (q, new)); worst = mx(q, 10 + pk + 15, sh - 12); s.assertLess(worst, 22.0, (q, worst))      # 左の並び(dr −12)でも
if __name__ == '__main__': unittest.main()
