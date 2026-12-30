"""python server/test_compare.py — 差分の分析を、答えの分かっている記録で確かめる(予想は docs/差分分析.md 4 章)。約 3 分"""
import csv, json, os, shutil, sys, tempfile, time, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, compare as C, server as SV; from safety import JOINTS
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); KEY = 'ring_s_-60_60_2_0'
def setup(tau):
    kit = tempfile.mkdtemp(); os.mkdir(kit + '/config'); shutil.copy(ROOT + '/config/common.toml', kit + '/config/'); os.symlink(ROOT + '/models', kit + '/models'); return kit, SV.Controller(SV.MockArm(tau=tau), kit)
def replay(tau, speed=1):
    kit, c = setup(tau); c.post('/v1/torque', {'on': True}); c.post('/v1/slow', {'on': False}); time.sleep(.2); c.post('/v1/model/prepare', dict(model='g3g', mode='replay', piece='ring_s', src=-60, dst=60, speed=speed)); c.post('/v1/model/start', {}); t = time.time()
    while c.model.phase == 'running' and time.time() - t < 200: time.sleep(.1)
    why = c.model.why; time.sleep(.2); c.f.flush(); return kit, c, why
class T(unittest.TestCase):
    def test_E1_シミュレーションの遅れ(s):
        with open(f'{ROOT}/models/g3g/sim_ref/{KEY}.json') as f: v = [x['total'] for x in json.load(f)['fit']]
        print('E1', v); [s.assertTrue(.4 <= x <= .6) for x in v]
    def test_E2_E3_E6_指令を送る(s):
        kit, c, why = replay(.1); s.assertEqual(why, 'end'); d = c.dir; s.assertEqual(c.safe.state, 'HOLD')
        n0 = time.perf_counter(); c.post('/v1/compare', dict(record=os.path.basename(d), k=1, model='g3g'))
        while c.cmp['phase'] == 'running': time.sleep(.05)
        sec = time.perf_counter() - n0; time.sleep(.1); s.assertEqual(c.cmp['phase'], 'done', c.cmp); c.f.flush(); r = json.load(open(d + '/compare_1.json'))
        m = [float(x['mono']) for x in csv.DictReader(open(d + '/motor.csv'))]; g = max(b - a for a, b in zip(m, m[1:]) if a >= n0); print('E6 計算', round(sec, 1), '秒、その間の最大の間隔', round(g * 1e3), 'ms'); s.assertLess(g, .06)
        F = [j['fit'] for j in r['joints'][:5]]; print('E2', [(x['tau'], x['delay'], x['total'], x['offset'], x['K'], x['rms']) for x in F]); [print('  ', x) for x in r['find'] + r['note']]
        [s.assertTrue(.08 <= x['total'] <= .15, x) for x in F if x['ok']]; s.assertEqual(r['ref'], KEY); s.assertTrue(r['same'])
        e, t, cmd, act, mod, gap = C.load_real(d, 1); p = act.copy()
        for _ in range(4): tg = np.array([C.tau_g(a) for a in p[::5]]); tg = np.stack([np.interp(t, t[::5], tg[:, k]) for k in range(5)], 1); p = act.copy(); p[:, :5] -= np.degrees(tg / 10)      # 下がったあとの姿勢の重さで、つり合わせる
        a2 = p.copy(); a2[:, 1] += 2
        f = C.arm_fit(t, cmd, a2); print('E3', f[1:4]); s.assertTrue(1.7 <= f[1]['offset'] <= 2.3); [s.assertTrue(8 <= f[k]['K'] <= 12) for k in (1, 2)]; s.assertTrue(f[3]['K'] is None or 8 <= f[3]['K'] <= 12)      # 手首は重さによる下がりが小さい(幅 約 0.3°)。arm_fit は、当てはめが 0.03° より良くならなければ、たれとみなさない(None)
        c.close(); shutil.rmtree(kit)
    def test_ゆっくり送る(s):
        kit, c = setup(.1); c.post('/v1/torque', {'on': True}); time.sleep(.1); B = dict(model='g3g', mode='replay', piece='ring_s', src=-60, dst=60)
        for b in (dict(B, speed=2), dict(B, speed=1, piece='ring_l')): s.assertRaises(ValueError, c.post, '/v1/model/prepare', b)
        c.post('/v1/model/prepare', dict(B, speed=1)); s.assertTrue(c.model.check()); c.post('/v1/model/prepare', dict(B, speed=.25)); s.assertEqual(c.model.check(), []); c.post('/v1/model/start', {}); time.sleep(2); c.post('/v1/stop', {}); time.sleep(.3); s.assertEqual((c.safe.state, c.model.phase), ('STOPPED', 'ready')); c.close(); shutil.rmtree(kit)
    def test_遅い腕(s):
        kit, c, why = replay(.5); print('遅れ 0.5 秒の腕:', why, c.safe.state, c.safe.reason); c.close(); shutil.rmtree(kit)
    def test_断る(s):
        kit, c = setup(.1)
        for b in (dict(record='../x', k=1, model='g3g'), dict(record='x', k=1, model='g3g'), dict(record=os.path.basename(c.dir), k=0, model='g3g'), dict(record=os.path.basename(c.dir), k=1, model='../g3g')): s.assertRaises(ValueError, c.post, '/v1/compare', b)
        c.post('/v1/compare', dict(record=os.path.basename(c.dir), k=1, model='g3g')); time.sleep(1.5); s.assertEqual(c.cmp['phase'], 'error'); s.assertIn('0 手', c.cmp['message']); c.close(); shutil.rmtree(kit)
if __name__ == '__main__': unittest.main(verbosity=1, warnings='ignore')
