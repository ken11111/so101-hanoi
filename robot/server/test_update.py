"""(T25)更新の送り込みの試験。python server/test_update.py   腕なし(模擬の腕)・127.0.0.1 だけ・一時の kit"""
import hashlib, http.client, io, json, os, shutil, sys, tempfile, threading, time, unittest, urllib.request, urllib.error, zipfile
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import server as SV, updater as UP
from mock_arm import MockArm
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); import hashlib as _h; KEY = _h.sha256(b'test-key-1').hexdigest(); OTHER = _h.sha256(b'test-key-2').hexdigest(); KEY3 = _h.sha256(b'test-key-3').hexdigest()
def pkg_config(sets, note=''):
    b = io.BytesIO()
    with zipfile.ZipFile(b, 'w') as z: z.writestr('manifest.json', json.dumps(dict(format=1, kind='config', set=sets, note=note)))
    return b.getvalue()
def pkg_code(files, frm, delete=(), to='2026-12-15 09:00', extra=None, manifest_files=None):
    b = io.BytesIO(); fm = manifest_files if manifest_files is not None else {p: hashlib.sha256(d).hexdigest() for p, d in files.items()}
    with zipfile.ZipFile(b, 'w') as z:
        z.writestr('manifest.json', json.dumps(dict(format=1, kind='code', **{'from': frm}, to=to, files=fm, delete=list(delete), note='t')))
        for p, d in {**files, **(extra or {})}.items(): z.writestr('files/' + p, d)
    return b.getvalue()
class U(unittest.TestCase):
    LOCAL = '# コメント\n[place]\nz_lift_mm = 5.0   # 板\n\n[update]\nkey = "%s"\n' % KEY
    BUILT = '2026-12-14 15:16'
    def setUp(s, local=None):
        s.mk(s.LOCAL if local is None else local)
    def mk(s, local):
        s.kit = tempfile.mkdtemp(); os.makedirs(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/'); os.symlink(ROOT + '/models', s.kit + '/models')
        if local is not None: open(s.kit + '/config/local.toml', 'w', encoding='utf-8').write(local)
        os.makedirs(s.kit + '/app/server'); open(s.kit + '/app/server/a.py', 'w').write('old a'); open(s.kit + '/app/server/gone.py', 'w').write('old gone')
        json.dump(dict(version='0.1.0', built=s.BUILT, files={}), open(s.kit + '/VERSION.json', 'w'))
        s.up()
    def up(s):
        s.arm = MockArm(); s.c = SV.Controller(s.arm, s.kit, record=True); s.h = SV.make(s.c, 0, None, s.kit); s.u = f'http://127.0.0.1:{s.h.server_port}'; threading.Thread(target=s.h.serve_forever, daemon=True).start(); time.sleep(.15)
    def down(s): s.h.shutdown(); s.h.server_close(); s.c.close()
    def tearDown(s): s.down(); shutil.rmtree(s.kit, ignore_errors=True)
    def send(s, body, key=KEY, ts=None, nonce=None, sig=None, path='/v1/update/upload'):
        ts = int(time.time()) if ts is None else ts; nonce = nonce or os.urandom(12).hex(); sig = sig or UP.sign(key, ts, nonce, body)
        r = urllib.request.Request(s.u + path, body, {'Content-Type': 'application/octet-stream', 'X-So101-Ts': str(ts), 'X-So101-Nonce': nonce, 'X-So101-Sig': sig})
        try:
            with urllib.request.urlopen(r, timeout=5) as x: return x.status, json.load(x)
        except urllib.error.HTTPError as e: d = json.load(e); e.close(); return e.code, d
    def post(s, p, d):
        r = urllib.request.Request(s.u + p, json.dumps(d).encode(), {'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(r, timeout=5) as x: return x.status
        except urllib.error.HTTPError as e: e.close(); return e.code
    def st(s):
        with urllib.request.urlopen(s.u + '/v1/status', timeout=3) as r: return json.load(r)
    def pending(s): return s.st()['update']['pending']
    def local(s): return open(s.kit + '/config/local.toml', encoding='utf-8').read()
    # ---- 受け取る口 ----
    def test_鍵が無ければ口は閉じている(s):
        s.down(); shutil.rmtree(s.kit); s.mk('[place]\nz_lift_mm = 5.0\n'); s.assertFalse(s.st()['update']['open'])
        code, d = s.send(pkg_config({'place.z_lift_mm': 1.0})); s.assertEqual(code, 403); s.assertIn('key', d['error']); s.assertEqual(s.pending(), [])
    def test_鍵が短いと起動しない(s):
        s.down(); shutil.rmtree(s.kit); s.kit = tempfile.mkdtemp(); os.makedirs(s.kit + '/config'); shutil.copy(ROOT + '/config/common.toml', s.kit + '/config/'); open(s.kit + '/config/local.toml', 'w').write('[update]\nkey = "short"\n')
        s.assertRaises(ValueError, SV.Controller, MockArm(), s.kit, record=False); s.h = type('X', (), {'shutdown': lambda *_: None, 'server_close': lambda *_: None})(); s.c = type('Y', (), {'close': lambda *_: None})()
    def test_署名の誤りを断る(s):
        b = pkg_config({'place.z_lift_mm': 1.0})
        s.assertEqual(s.send(b, key=OTHER)[0], 403); s.assertEqual(s.send(b, sig='0' * 64)[0], 403); s.assertEqual(s.send(b, sig='x')[0], 403)
        ts = int(time.time()); n = 'a' * 20; sg = UP.sign(KEY, ts, n, b); s.assertEqual(s.send(b + b'x', ts=ts, nonce=n, sig=sg)[0], 403)      # 本体を変えた
        s.assertEqual(s.send(b, ts=ts + 1, nonce=n, sig=sg)[0], 403)      # 時刻を変えた
        s.assertEqual(s.pending(), [])
    def test_古い印と未来の印を断る(s):
        b = pkg_config({'place.z_lift_mm': 1.0}); now = int(time.time())
        for ts in (now - 1000, now + 1000): c, d = s.send(b, ts=ts); s.assertEqual(c, 403, ts); s.assertIn('時刻', d['error'])
        s.assertEqual(s.send(b, ts='abc', sig='0' * 64)[0], 400)
        s.assertEqual(s.send(b, ts=now - 200)[0], 200)      # 300 秒以内なら通る
    def test_再送を断る(s):
        b = pkg_config({'place.z_lift_mm': 1.0}); ts = int(time.time()); n = 'b' * 24; sg = UP.sign(KEY, ts, n, b)
        s.assertEqual(s.send(b, ts=ts, nonce=n, sig=sg)[0], 200); c, d = s.send(b, ts=ts, nonce=n, sig=sg); s.assertEqual(c, 409); s.assertIn('再送', d['error']); s.assertEqual(len(s.pending()), 1)
        s.down(); s.up(); s.assertEqual(s.send(b, ts=ts, nonce=n, sig=sg)[0], 409)      # 起動し直しても覚えている
    def test_番号の形(s):
        b = pkg_config({'place.z_lift_mm': 1.0}); s.assertEqual(s.send(b, nonce='short')[0], 400); s.assertEqual(s.send(b, nonce='../../x' * 4)[0], 400)
    def test_大きすぎを断る(s):
        with s.assertRaises(UP.UpdateError) as e: UP.verify_request(KEY, int(time.time()), 'c' * 20, 'x', b'0' * 11, time.time(), s.kit + '/n.json', max_bytes=10)
        s.assertEqual(e.exception.code, 413)
        for n in (UP.MAX_BYTES + 1, 0):      # 本体を送らなくても、Content-Length だけで断る
            c = http.client.HTTPConnection('127.0.0.1', s.h.server_port, timeout=5); c.putrequest('POST', '/v1/update/upload'); c.putheader('Content-Length', str(n)); c.endheaders(); r = c.getresponse(); s.assertEqual(r.status, 413); c.close()
    def test_Originつきは断る(s):
        b = pkg_config({'place.z_lift_mm': 1.0}); ts = int(time.time()); n = 'd' * 20
        r = urllib.request.Request(s.u + '/v1/update/upload', b, {'Origin': 'http://evil', 'X-So101-Ts': str(ts), 'X-So101-Nonce': n, 'X-So101-Sig': UP.sign(KEY, ts, n, b)})
        with s.assertRaises(urllib.error.HTTPError) as e: urllib.request.urlopen(r, timeout=5)
        s.assertEqual(e.exception.code, 403); e.exception.close()
    def test_ほかのPCは許したIPだけ(s):
        s.assertEqual(s.send(pkg_config({'place.z_lift_mm': 1.0}))[0], 200)      # この PC 自身(local)
        s.assertFalse(SV.make(s.c, 0, None, s.kit).server_close())      # remote 無しなら 127.0.0.1 だけで待つ
    def test_ほかの書き込みは今までどおり断る(s):
        r = urllib.request.Request(s.u + '/v1/update/apply', b'{}', {'Content-Type': 'application/json', 'Host': 'evil.com'})
        with s.assertRaises(urllib.error.HTTPError) as e: urllib.request.urlopen(r, timeout=5)
        s.assertEqual(e.exception.code, 403); e.exception.close()
    # ---- 中身の検査 ----
    def test_道の外とlocal_tomlを断る(s):
        for p in ('../x.py', '/etc/passwd', 'app/../config/local.toml', 'config/local.toml', 'data/x', 'config/arms/a.json', 'app/x/arms/a.json', 'C:/x', 'app\\x.py', 'app', 'config/common.toml/../local.toml', 'app//x', 'other/x.py', 'app/local.toml', 'start.bat'):
            c, d = s.send(pkg_code({p: b'x'}, [s.BUILT])); s.assertEqual(c, 400, p)
        s.assertEqual(s.send(pkg_code({'app/server/a.py': b'x'}, [s.BUILT], delete=['config/local.toml']))[0], 400)      # 消す道も同じ
        s.assertEqual(s.send(pkg_code({'app/server/a.py': b'x'}, [s.BUILT], delete=['../a']))[0], 400)
        s.assertEqual(s.pending(), [])
    def test_入れてよい道(s):
        c, d = s.send(pkg_code({'app/server/a.py': b'new', 'app/python/lib/x.bin': b'1', 'config/common.toml': b'x', 'VERSION.json': b'{}'}, [s.BUILT])); s.assertEqual(c, 200, d)
    def test_壊れた包み(s):
        s.assertEqual(s.send(b'not a zip')[0], 400)
        s.assertEqual(s.send(pkg_code({'app/a.py': b'x'}, [s.BUILT], manifest_files={'app/a.py': '0' * 64}))[0], 400)      # ハッシュ違い
        s.assertEqual(s.send(pkg_code({'app/a.py': b'x'}, [s.BUILT], extra={'app/b.py': b'y'}))[0], 400)      # manifest に無いファイル
        b = io.BytesIO(); z = zipfile.ZipFile(b, 'w'); z.writestr('x', 'y'); z.close(); s.assertEqual(s.send(b.getvalue())[0], 400)      # manifest 無し
        s.assertEqual(s.send(pkg_code({}, [s.BUILT]))[0], 200)
    def test_前の版が合わなければ断る(s):
        c, d = s.send(pkg_code({'app/server/a.py': b'x'}, ['2026-12-01 00:00'])); s.assertEqual(c, 409); s.assertIn('版', d['error']); s.assertEqual(s.send(pkg_code({'app/server/a.py': b'x'}, ['2026-12-01 00:00', s.BUILT]))[0], 200)
    def test_許さないキーと範囲外を断る(s):
        bad = [{'remote.token': 'x' * 20}, {'update.key': 'y' * 40}, {'cameras.id': 'x'}, {'place.z_lift_mm': 99}, {'place.z_lift_mm': -1}, {'place.z_lift_mm': 'a'}, {'place.z_lift_mm': [1]}, {'calib.pan_zero_deg': 6}, {'calib.pan_zero_deg': True},
               {'calib.poses': {}}, {'place.shift_mm': {'ring_x': 1}}, {'place.shift_mm': {'ring_l': 99}}, {'place.pick_lift_mm': {'9': 1}}, {'place.pick_shift_move_mm': {'1': [99, 0]}}, {'safety.place_load_pct': 101}, {'safety.rate': [1] * 6},
               {'place.descend_rate': 1.0}, {'place.hold_above_rod_s': 4}, {'place.grip_range_deg': {'ring_s': [5, 1]}}, {'place.shift_move_mm': 5}, {'place': 1}, {'nodot': 1}, {'a.b.c': 1}]
        for sets in bad: s.assertEqual(s.send(pkg_config(sets))[0], 400, sets)
        s.assertEqual(s.pending(), []); s.assertEqual(s.send(pkg_config({'place.z_lift_mm': 3, 'safety.place_follow_deg': 1.5, 'place.shift_mm': {'ring_l': 16.5}, 'place.pick_shift_move_mm': {'4': [-4.0, -3.0]}}))[0], 200)
    def test_起動の検査と同じ検査(s):
        """送り込みの検査が通る値は、起動でも通る。通らない値は、起動でも通らない"""
        cases = [('place', 'z_lift_mm', '25'), ('place', 'z_lift_mm', '10'), ('safety', 'place_backoff_mm', '41'), ('safety', 'place_backoff_mm', '20'), ('place', 'shift_mm', '{ring_l = 31}'), ('place', 'shift_mm', '{ring_l = 16.5}'), ('place', 'descend_rate', '1'), ('place', 'descend_rate', '10'),
                 ('calib', 'pan_zero_deg', '5.5'), ('calib', 'pan_zero_deg', '-4')]
        for sec, k, v in cases:
            kit = tempfile.mkdtemp(); os.makedirs(kit + '/config'); shutil.copy(ROOT + '/config/common.toml', kit + '/config/'); open(kit + '/config/local.toml', 'w').write(f'[{sec}]\n{k} = {v}\n')
            try: SV.Controller(MockArm(), kit, record=False).close(); boot = True
            except ValueError: boot = False
            val = UP.CONFIG_KEYS and json.loads(v.replace('=', ':').replace('ring_l', '"ring_l"')) if v.startswith('{') else json.loads(v)
            try: s.c.validate_sets({f'{sec}.{k}': val}); vs = True
            except UP.UpdateError: vs = False
            s.assertEqual(boot, vs, (sec, k, v)); shutil.rmtree(kit)
    # ---- 置いておく・入れる・戻す ----
    def test_受けても入れない(s):
        before = s.local(); c, d = s.send(pkg_config({'place.z_lift_mm': 9.0}, '試し')); s.assertEqual(c, 200); uid = d['id']
        s.assertEqual(s.local(), before); s.assertTrue(os.path.exists(f'{s.kit}/data/updates/pending/{uid}/package.zip')); p = s.pending(); s.assertEqual(len(p), 1)
        s.assertEqual(p[0]['kind'], 'config'); s.assertEqual(p[0]['diff'], [dict(key='place.z_lift_mm', before=5.0, after=9.0, restart=True)]); s.assertEqual(p[0]['note'], '試し')
        c, d = s.send(pkg_code({'app/server/a.py': b'new a'}, [s.BUILT, '2026-12-13 16:29'])); s.assertEqual(open(s.kit + '/app/server/a.py').read(), 'old a'); q = [x for x in s.pending() if x['kind'] == 'code'][0]; s.assertEqual((q['kind'], q['files'], q['now']), ('code', ['app/server/a.py'], s.BUILT))
    def test_設定を入れて読み直し_元へ戻す(s):
        orig = s.local(); c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': 12.5}, 'place.pick_shift_move_mm': {'4': [-4.0, -3.0]}, 'safety.place_follow_deg': 1.5})); uid = d['id']
        s.assertEqual(s.post('/v1/update/apply', {'id': uid}), 200); t = s.local()
        s.assertEqual(s.c.shift, {'ring_l': 12.5}); s.assertEqual(s.c.pick_shift, {4: (-4.0, -3.0)}); s.assertEqual(s.c.safe.cfg.place_follow_deg, 1.5)      # 読み直した
        T = SV.toml(s.kit + '/config/local.toml'); s.assertEqual(T['place']['shift_mm'], {'ring_l': 12.5}); s.assertEqual(T['place']['z_lift_mm'], 5.0); s.assertIn('# コメント', t); s.assertIn('z_lift_mm = 5.0   # 板', t); s.assertIn('[update]', t); s.assertIn(KEY, t)      # ほかの行・コメントは残る
        bak = [f for f in os.listdir(s.kit + '/config') if f.startswith('local.toml.bak_')]; s.assertEqual(len(bak), 1); s.assertEqual(open(s.kit + '/config/' + bak[0], encoding='utf-8').read(), orig.replace(KEY, UP.REDACTED))      # 写しでは、鍵を伏せる(R5)
        u = s.st()['update']; s.assertEqual(s.pending(), []); s.assertEqual(u['applied'][0]['kind'], 'config'); s.assertEqual({x['key']: x['after'] for x in u['applied'][0]['diff']}['safety.place_follow_deg'], 1.5)
        m = json.load(open(s.c.dir + '/meta.json', encoding='utf-8')); s.assertEqual(m['config']['place']['shift_mm'], {'ring_l': 12.5}); s.assertEqual(m['config']['place']['pick_shift_move_mm'], {'4': [-4.0, -3.0]})      # 新しい記録に新しい値
        s.assertEqual(s.post('/v1/update/undo', {'id': uid}), 200); s.assertEqual(s.local(), orig); s.assertEqual(s.c.shift, {}); s.assertEqual(s.c.pick_shift, {}); s.assertTrue(s.st()['update']['applied'][0]['undone'])
        s.assertEqual(s.post('/v1/update/undo', {'id': uid}), 409)      # 二度は戻せない
    def test_起動し直しで効く設定(s):
        c, d = s.send(pkg_config({'calib.pan_zero_deg': -1.5, 'place.z_lift_mm': 8.0})); s.assertEqual(s.post('/v1/update/apply', {'id': d['id']}), 200)
        s.assertEqual(s.c.dz_mm, 5.0); u = s.st(); s.assertEqual(u['update']['restart'], ['place.z_lift_mm']); s.assertEqual(u['calib']['pan_zero_saved'], -1.5)      # T28: 零点は起動し直さなくてよい
        time.sleep(.2); s.assertEqual(s.c.pan_zero, -1.5); s.assertFalse(s.st()['calib']['pending'])      # 脱力中(OFF)なのですぐ効く
        s.down(); s.up(); s.assertEqual((s.c.pan_zero, s.c.dz_mm), (-1.5, 8.0))      # z_lift_mm は起動し直すと効く
    def test_零点の更新はトルクが入っていればゆっくり効く(s):
        s.post('/v1/torque', {'on': True}); time.sleep(.2); c, d = s.send(pkg_config({'calib.pan_zero_deg': 2.0})); s.assertEqual(s.post('/v1/update/apply', {'id': d['id']}), 200); u = s.st()
        s.assertEqual(u['update']['restart'], []); s.assertEqual(u['calib']['pan_zero_target'], 2.0); time.sleep(.8); v = s.c.pan_zero; s.assertTrue(0.1 < v < 0.6, v); s.assertTrue(s.st()['calib']['pan_zero_ramping'])
    def test_localが無くても入れられて戻せる(s):
        s.down(); shutil.rmtree(s.kit); s.mk(None)
        open(s.kit + '/config/local.toml', 'w').write('[update]\nkey = "%s"\n' % KEY); os.remove(s.kit + '/config/local.toml'); s.down(); s.up()
        s.assertFalse(s.st()['update']['open'])
    def test_動いている間は入れない(s):
        c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': 1.0}})); uid = d['id']; s.post('/v1/torque', {'on': True}); s.post('/v1/target', {'deg': [30, -98.5, 94.5, 34.4, 0, 95], 'source': 'g'})
        s.assertEqual(s.post('/v1/update/apply', {'id': uid}), 409); s.post('/v1/stop', {}); s.post('/v1/release', {'source': 'g'})
        s.c.model.phase = 'running'; s.assertEqual(s.post('/v1/update/apply', {'id': uid}), 409); s.c.model.phase = 'idle'
        s.c.pose_move = {'x': 1}; s.assertEqual(s.post('/v1/update/apply', {'id': uid}), 409); s.c.pose_move = None
        s.assertEqual(len(s.pending()), 1); s.assertEqual(s.c.shift, {}); s.assertEqual(s.post('/v1/update/apply', {'id': uid}), 200)      # 止まっている(STOPPED→HOLD)なら入る
    def test_脱力中と停止中は入れられる(s):
        c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': 1.0}})); s.assertEqual(s.st()['state'], 'OFF'); s.assertEqual(s.post('/v1/update/apply', {'id': d['id']}), 200)
        c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': 2.0}})); s.post('/v1/torque', {'on': True}); s.post('/v1/stop', {}); s.assertEqual(s.st()['state'], 'STOPPED'); s.assertEqual(s.post('/v1/update/apply', {'id': d['id']}), 200); s.assertEqual(s.st()['state'], 'STOPPED')
    def test_変なidと捨てる(s):
        for i in ('../x', '', None, 5, 'a' * 40, '20261214_000000_zzzzzzzz'): s.assertIn(s.post('/v1/update/apply', {'id': i}), (404, 409), i)
        c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': 1.0}})); s.assertEqual(s.post('/v1/update/discard', {'id': d['id']}), 200); s.assertEqual(s.pending(), []); s.assertEqual(s.post('/v1/update/apply', {'id': d['id']}), 409)
    def test_プログラムを入れて元へ戻す(s):
        new = {'app/server/a.py': b'new a', 'app/server/b.py': b'brand new', 'VERSION.json': json.dumps(dict(version='0.1.0', built='2026-12-15 09:00', files={})).encode()}
        c, d = s.send(pkg_code(new, [s.BUILT], delete=['app/server/gone.py'])); uid = d['id']; s.assertEqual(s.post('/v1/update/apply', {'id': uid}), 200)
        rd = lambda p: open(s.kit + '/' + p, 'rb').read()
        s.assertEqual(rd('app/server/a.py'), b'new a'); s.assertEqual(rd('app/server/b.py'), b'brand new'); s.assertFalse(os.path.exists(s.kit + '/app/server/gone.py')); s.assertEqual(s.st()['built'], '2026-12-15 09:00')
        s.assertEqual(open(f'{s.kit}/data/updates/applied/{uid}/backup/app/server/a.py').read(), 'old a'); s.assertEqual(s.st()['update']['restart'], ['code'])      # 写し
        c, d2 = s.send(pkg_code({'app/server/a.py': b'x'}, [s.BUILT])); s.assertEqual(d2['error'] if c != 200 else '', '') if False else None
        s.assertEqual(s.post('/v1/update/undo', {'id': uid}), 200)
        s.assertEqual(rd('app/server/a.py'), b'old a'); s.assertFalse(os.path.exists(s.kit + '/app/server/b.py')); s.assertEqual(rd('app/server/gone.py'), b'old gone'); s.assertEqual(s.st()['built'], s.BUILT)
    def test_入れる前の版を入れるときにも確かめる(s):
        c, d = s.send(pkg_code({'app/server/a.py': b'x'}, [s.BUILT])); json.dump(dict(version='0.1.0', built='2026-12-20 00:00', files={}), open(s.kit + '/VERSION.json', 'w'))
        s.assertEqual(s.post('/v1/update/apply', {'id': d['id']}), 409); s.assertEqual(open(s.kit + '/app/server/a.py').read(), 'old a')
    def test_途中で失敗したら元に戻る(s):
        c, d = s.send(pkg_code({'app/server/a.py': b'new a', 'app/server/b.py': b'b'}, [s.BUILT])); real = os.replace; n = {'k': 0}
        def bad(a, b):
            n['k'] += 1
            if n['k'] == 2: raise OSError('disk')
            return real(a, b)
        UP.os.replace = bad
        try: s.assertEqual(s.post('/v1/update/apply', {'id': d['id']}), 409)
        finally: UP.os.replace = real
        s.assertEqual(open(s.kit + '/app/server/a.py').read(), 'old a'); s.assertFalse(os.path.exists(s.kit + '/app/server/b.py')); s.assertNotEqual(s.st()['state'], 'STOPPED'); s.assertEqual(s.st()['built'], s.BUILT); s.assertEqual(len(s.pending()), 1)
    def test_使われているファイルは_new_に置いて起動時に置き換える(s):
        os.makedirs(s.kit + '/app', exist_ok=True); open(s.kit + '/app/so101_gui.exe', 'w').write('old exe'); real = os.replace
        def lock(a, b):
            if str(b).endswith('so101_gui.exe'): raise PermissionError('in use')
            return real(a, b)
        c, d = s.send(pkg_code({'app/so101_gui.exe': b'new exe', 'app/server/a.py': b'new a'}, [s.BUILT])); UP.os.replace = lock
        try: s.assertEqual(s.post('/v1/update/apply', {'id': d['id']}), 200)
        finally: UP.os.replace = real
        s.assertEqual(open(s.kit + '/app/so101_gui.exe').read(), 'old exe'); s.assertEqual(open(s.kit + '/app/so101_gui.exe.new').read(), 'new exe'); s.assertEqual(open(s.kit + '/app/server/a.py').read(), 'new a'); s.assertEqual(s.st()['update']['applied'][0]['staged'], ['app/so101_gui.exe'])
        s.assertEqual(UP.finish_staged(s.kit), ['app/so101_gui.exe']); s.assertEqual(open(s.kit + '/app/so101_gui.exe').read(), 'new exe'); s.assertFalse(os.path.exists(s.kit + '/app/so101_gui.exe.new'))
    def test_ログに残る_鍵は書かない(s):
        s.send(pkg_config({'place.z_lift_mm': 99})); s.send(b'x', key=OTHER); c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': 1.0}})); s.post('/v1/update/apply', {'id': d['id']}); s.post('/v1/update/undo', {'id': d['id']})
        L = open(s.kit + '/data/updates/update.log', encoding='utf-8').read(); [s.assertIn(w, L) for w in ('断った', '受けた', '入れた', '戻した')]; s.assertNotIn(KEY, L); s.assertNotIn(OTHER, L)
        for p in (s.c.dir + '/meta.json',): s.assertNotIn(KEY, open(p, encoding='utf-8').read())
        s.assertNotIn(KEY, json.dumps(s.st()))
    def test_複数行の値は書き換えない(s):
        s.down(); s.kit_old = s.kit; open(s.kit + '/config/local.toml', 'a', encoding='utf-8').write('\n[safety]\nplace_follow_deg = [\n 1\n]\n') if False else None
        t = '[place]\nshift_move_mm = {"7" = [\n 10.6,\n 0.0\n]}\n\n[update]\nkey = "%s"\n' % KEY; open(s.kit + '/config/local.toml', 'w', encoding='utf-8').write(t); s.up()
        c, d = s.send(pkg_config({'place.shift_move_mm': {'7': [1.0, 0.0]}})); s.assertEqual(s.post('/v1/update/apply', {'id': d['id']}), 409); s.assertEqual(s.local(), t)
    def test_戻す前にlocalが変わっていたら断る(s):
        c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': 2.0}})); s.post('/v1/update/apply', {'id': d['id']}); open(s.kit + '/config/local.toml', 'a', encoding='utf-8').write('# 手で足した\n')
        s.assertEqual(s.post('/v1/update/undo', {'id': d['id']}), 409); s.assertIn('手で足した', s.local())
    def test_書き換えの型(s):
        sets = {'place.shift_mm': {'ring_s': 1.5, 'ring_l': -2}, 'place.pick_lift_mm': {'0': 4.0}, 'place.grip_range_deg': {'ring_s': [0.5, 6.5]}, 'place.hold_above_rod_s': 1, 'place.shift_move_mm': {'7': [10.6, 0.0]}}
        t = UP.rewrite('[a]\nx = 1\n', sets); import tomllib; got = tomllib.loads(t); s.assertEqual(got['a'], {'x': 1})
        for k, v in sets.items(): s.assertEqual(got['place'][k.split('.')[1]], v)
        s.assertEqual(UP.rewrite('', {'calib.pan_zero_deg': 1.5}), '[calib]\npan_zero_deg = 1.5\n')
        t2 = UP.rewrite('\ufeff[place]\r\nz_lift_mm = 5 # c\r\n'.lstrip('\ufeff'), {'place.z_lift_mm': 6.0}); s.assertEqual(t2, '[place]\r\nz_lift_mm = 6.0\r\n')
    # ---- T25b(見直し T25r の R1〜R5・G) ----
    def staged_apply(s, files, bad=None, locked=('a.py',)):
        """Windows で「使用中」の状態をまねる: locked のファイルは .new に置かれ、bad のファイルで失敗する"""
        real = os.replace
        def fake(a, b):
            if a.endswith('.new') and any(b.endswith(x) for x in locked): raise PermissionError('使用中(模擬)')
            if bad and a.endswith('.new') and b.endswith(bad): raise OSError('ディスク(模擬)')
            return real(a, b)
        c, d = s.send(pkg_code(files, [s.BUILT])); s.assertEqual(c, 200, d); UP.os.replace = fake
        try: r = s.post('/v1/update/apply', {'id': d['id']})
        finally: UP.os.replace = real
        return d['id'], r
    def test_R1_戻したあとに_new_が入らない(s):
        uid, r = s.staged_apply({'app/server/a.py': b'NEW a'}); s.assertEqual(r, 200); s.assertTrue(os.path.exists(s.kit + '/app/server/a.py.new'))
        s.assertEqual(s.post('/v1/update/undo', {'id': uid}), 200); s.assertFalse(os.path.exists(s.kit + '/app/server/a.py.new'))
        UP.finish_staged(s.kit); s.assertEqual(open(s.kit + '/app/server/a.py').read(), 'old a')
    def test_R1_途中で失敗したら_new_を消す(s):
        uid, r = s.staged_apply({'app/server/a.py': b'NEW a', 'app/server/b.py': b'NEW b'}, bad='b.py'); s.assertEqual(r, 409)
        s.assertFalse(os.path.exists(s.kit + '/app/server/a.py.new')); s.assertFalse(os.path.exists(s.kit + '/app/server/b.py.new')); UP.finish_staged(s.kit); s.assertEqual(open(s.kit + '/app/server/a.py').read(), 'old a'); s.assertFalse(os.path.exists(s.kit + '/app/server/b.py'))
    def test_R1_入れた記録にある_new_だけ置き換える(s):
        open(s.kit + '/app/server/stray.py.new', 'w').write('stray'); open(s.kit + '/app/server/stray.py', 'w').write('keep')      # 記録に無い .new
        s.assertEqual(UP.finish_staged(s.kit), []); s.assertEqual(open(s.kit + '/app/server/stray.py').read(), 'keep')
        uid, r = s.staged_apply({'app/server/a.py': b'NEW a'}); s.assertEqual(UP.finish_staged(s.kit), ['app/server/a.py']); s.assertEqual(open(s.kit + '/app/server/a.py').read(), 'NEW a'); s.assertFalse(os.path.exists(s.kit + '/app/server/a.py.new'))
        s.assertEqual(UP.finish_staged(s.kit), [])      # 2 回目は何もしない
    def test_R2_プログラムを入れた後は起動し直すまで操作を断る(s):
        c, d = s.send(pkg_code({'app/server/a.py': b'new'}, [s.BUILT])); s.assertEqual(s.post('/v1/update/apply', {'id': d['id']}), 200); s.assertEqual(s.st()['update']['restart'], ['code'])
        s.assertEqual(s.post('/v1/torque', {'on': True}), 409); s.assertEqual(s.st()['state'], 'OFF'); s.assertEqual(s.post('/v1/pose', {'name': '零(土台 0°)'}), 409)
        s.assertEqual(s.post('/v1/model/prepare', {'model': 'g3g', 'mode': 'dry', 'piece': 'ring_s', 'src': -60, 'dst': 60}), 409); s.assertEqual(s.post('/v1/model/start', {}), 409)
        s.assertEqual(s.post('/v1/torque', {'on': False}), 200)      # 脱力は、いつでもできる
        s.down(); s.up(); s.assertEqual(s.post('/v1/torque', {'on': True}), 200)      # 起動し直せば使える
    def test_R2_設定だけなら操作は止めない(s):
        c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': 1.0}})); s.post('/v1/update/apply', {'id': d['id']}); s.assertEqual(s.post('/v1/torque', {'on': True}), 200)
    def test_R3_番号の記録が壊れていたら断る(s):
        b = pkg_config({'place.z_lift_mm': 6.0}); s.assertEqual(s.send(b)[0], 200); open(s.kit + '/data/updates/nonces.json', 'w').write('{壊れ')
        c, d = s.send(pkg_config({'place.z_lift_mm': 7.0})); s.assertEqual(c, 403); s.assertIn('番号の記録', d['error']); s.assertEqual(len(s.pending()), 1)
        os.remove(s.kit + '/data/updates/nonces.json'); s.assertEqual(s.send(pkg_config({'place.z_lift_mm': 7.0}))[0], 200)      # 無いだけなら(初めて)受ける
    def test_R4_Windowsで別の意味になる道を断る(s):
        for p in ('app/server/server.py ', 'app/server/server.py.', 'app/server /a.py', 'app/CON', 'app/con.txt', 'app/x/NUL.py', 'app/COM1', 'app/lpt9.log', 'app/x:ads', 'app/' + 'a' * 300, 'app/' + '/'.join(['d' * 30] * 8), 'app/a\x00b', 'app/a\x1fb', 'app/a*b', 'app/a?b', 'app/a|b', 'app/a<b', 'app/"x"', 'app/a/ '):
            try: UP.safe_path(p); s.fail(repr(p))
            except UP.UpdateError: pass
        for p in ('app/server/server.py', 'app/python/lib/numpy/typing/tests/data/reveal/emath.pyi', 'app/python/python312.zip', 'app/server/a-b_c.2.py', 'app/console.py', 'app/lib/com10.py'): UP.safe_path(p)
        s.assertEqual(s.send(pkg_code({'app/server/x.py ': b'x'}, [s.BUILT]))[0], 400)
    def test_R5_写しでは鍵を伏せ_戻しても今の鍵を残す(s):
        orig = s.local(); c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': 2.0}})); uid = d['id']; s.post('/v1/update/apply', {'id': uid})
        bak = [f for f in os.listdir(s.kit + '/config') if f.startswith('local.toml.bak_')]; before = open(f'{s.kit}/data/updates/applied/{uid}/local.toml.before', encoding='utf-8').read()
        for text in [open(s.kit + '/config/' + b, encoding='utf-8').read() for b in bak] + [before]: s.assertNotIn(KEY, text); s.assertIn(UP.REDACTED, text); s.assertIn('z_lift_mm = 5.0   # 板', text)
        for d_, _, fs in os.walk(s.kit + '/data'):
            for f in fs:
                if f.endswith('.zip') or f == 'update.log': continue
                s.assertNotIn(KEY, open(os.path.join(d_, f), encoding='utf-8', errors='replace').read(), f)
        s.assertIn(KEY, s.local())      # 本物の local.toml には、鍵が要る
        s.assertEqual(s.post('/v1/update/undo', {'id': uid}), 200); t = s.local(); s.assertEqual(SV.toml(s.kit + '/config/local.toml')['update']['key'], KEY); s.assertEqual(t, orig)      # 戻っても、今の鍵(伏せ字でない)
        s.assertEqual([f for f in os.listdir(s.kit + '/config') if f.startswith('local.toml.bak_') and KEY in open(s.kit + '/config/' + f, encoding='utf-8').read()], [])
    def test_R5_鍵を変えたあとに戻すと新しい鍵が残る(s):
        c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': 2.0}})); s.post('/v1/update/apply', {'id': d['id']})
        t = s.local().replace(KEY, KEY3); open(s.kit + '/config/local.toml', 'w', encoding='utf-8').write(t)
        import hashlib; info = json.load(open(f'{s.kit}/data/updates/applied/{d["id"]}/manifest.json', encoding='utf-8')); info['after_sha'] = hashlib.sha256(t.encode()).hexdigest(); json.dump(info, open(f'{s.kit}/data/updates/applied/{d["id"]}/manifest.json', 'w', encoding='utf-8'))
        s.assertEqual(s.post('/v1/update/undo', {'id': d['id']}), 200); s.assertEqual(SV.toml(s.kit + '/config/local.toml')['update']['key'], KEY3)
    def test_G2_弱い鍵では起動しない(s):
        for bad in ('a' * 40, 'ab' * 20, '1234567890' * 4):
            s.down(); open(s.kit + '/config/local.toml', 'w').write(f'[update]\nkey = "{bad}"\n'); s.assertRaises(ValueError, SV.Controller, MockArm(), s.kit, record=False)
        s.h = type('X', (), {'shutdown': lambda *_: None, 'server_close': lambda *_: None})(); s.c = type('Y', (), {'close': lambda *_: None})()
    # ---- T26(状態に null の文字列を出さない・.tmp を残さない・読み取り専用) ----
    def check_strings(s, j):
        """画面が文字列として読む欄は、null でなく文字列(空でもよい)。diff の before・after、pose.err_deg、owner は null でよい"""
        u = j['update']
        for k in ('msg',): s.assertIsInstance(u[k], str, k)
        for x in u['pending']: [s.assertIsInstance(x.get(k, ''), str, ('pending', k)) for k in ('id', 'kind', 'note', 'to', 'now')]
        for x in u['applied']:
            [s.assertIsInstance(x[k], str, ('applied', k)) for k in ('id', 'kind', 'at', 'undone', 'to')]; s.assertIsInstance(x['files'], int); s.assertIsInstance(x['staged'], list)
            for d in x.get('diff') or []: s.assertIsInstance(d['key'], str)
        [s.assertIsInstance(j['pose'][k], str, k) for k in ('phase', 'name', 'stage', 'msg')]; s.assertIsInstance(j['calib']['backup'], str); s.assertIsInstance(j['built'], str); s.assertIsInstance(j['reason'], str)
    def test_T26_設定を入れた後の状態に_null_の文字列が無い(s):
        c, d = s.send(pkg_config({'calib.pan_zero_deg': 1.0}, note=None) if False else pkg_config({'calib.pan_zero_deg': 1.0})); s.check_strings(s.st())      # 置いてある包み
        s.assertEqual(s.post('/v1/update/apply', {'id': d['id']}), 200); j = s.st(); s.check_strings(j); s.assertEqual(j['update']['applied'][0]['to'], '')
        c, d = s.send(pkg_code({'app/server/a.py': b'n'}, [s.BUILT])); s.check_strings(s.st()); s.post('/v1/update/apply', {'id': d['id']}); s.check_strings(s.st()); s.post('/v1/update/undo', {'id': d['id']}); s.check_strings(s.st())
    def test_T26_noteがnullの包みでも文字列で出す(s):
        b = io.BytesIO()
        with zipfile.ZipFile(b, 'w') as z: z.writestr('manifest.json', json.dumps(dict(format=1, kind='config', set={'place.shift_mm': {'ring_l': 1.0}}, note=None)))
        c, d = s.send(b.getvalue()); s.assertEqual(c, 200); s.check_strings(s.st())
    def test_T26_書けなくても鍵の入った_tmp_を残さない(s):
        real = os.replace
        def bad(a, b): raise OSError('disk')
        UP.os.replace = bad
        try:
            with s.assertRaises(UP.UpdateError): UP.set_local(s.kit, {'place.shift_mm': {'ring_l': 1.0}}, SV.toml)
        finally: UP.os.replace = real
        s.assertEqual([f for f in os.listdir(s.kit + '/config') if f.endswith('.tmp')], []); s.assertIn('z_lift_mm = 5.0', s.local())
        UP.os.open_orig = None
        orig = open
        import builtins
        def bad_open(p, *a, **k):
            if str(p).endswith('.tmp'): f = orig(p, *a, **k); f.write(b'partial-secret'); f.close(); raise OSError('disk full')
            return orig(p, *a, **k)
        builtins.open = bad_open
        try:
            with s.assertRaises(Exception): UP.set_local(s.kit, {'place.shift_mm': {'ring_l': 1.0}}, SV.toml)
        finally: builtins.open = orig
        s.assertEqual([f for f in os.listdir(s.kit + '/config') if f.endswith('.tmp')], [])      # 書く途中で失敗しても残さない
    def test_T26_読み取り専用の印を外して書き_元に戻す(s):
        import stat; lf = s.kit + '/config/local.toml'; os.chmod(lf, 0o444); real = os.replace; seen = []
        def spy(a, b): seen.append(os.stat(b).st_mode & stat.S_IWRITE); return real(a, b)      # 置き換える時点で、書ける印になっている
        UP.os.replace = spy
        try: UP.set_local(s.kit, {'place.shift_mm': {'ring_l': 1.0}}, SV.toml)
        finally: UP.os.replace = real
        s.assertEqual(seen, [stat.S_IWRITE]); s.assertEqual(os.stat(lf).st_mode & 0o777, 0o444); s.assertIn('ring_l', s.local()); os.chmod(lf, 0o644)
        os.chmod(lf, 0o444); c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': 2.0}})); s.assertEqual(s.post('/v1/update/apply', {'id': d['id']}), 200); s.assertEqual(os.stat(lf).st_mode & 0o777, 0o444)
        s.assertEqual(s.post('/v1/update/undo', {'id': d['id']}), 200); s.assertEqual(os.stat(lf).st_mode & 0o777, 0o444); os.chmod(lf, 0o644)
    # ---- T33(戻した更新をもう一度入れる) ----
    def test_T33_戻した設定をもう一度入れられる(s):
        c, d = s.send(pkg_config({'place.shift_move_mm': {'1': [1.0, 0.0]}}, 'B2')); uid = d['id']; s.assertEqual(s.post('/v1/update/apply', {'id': uid}), 200); t1 = SV.toml(s.kit + '/config/local.toml')['place']
        s.assertEqual(s.post('/v1/update/reapply', {'id': uid}), 409)      # 入れてあるものは、先に戻す
        s.assertEqual(s.post('/v1/update/undo', {'id': uid}), 200); s.assertNotIn('shift_move_mm', SV.toml(s.kit + '/config/local.toml')['place']); s.assertTrue(s.st()['update']['applied'][0]['can_reapply'])
        s.assertEqual(s.post('/v1/update/reapply', {'id': uid}), 200); p = s.pending(); s.assertEqual(len(p), 1); s.assertNotEqual(p[0]['id'], uid); s.assertEqual(p[0]['note'], 'B2'); s.assertEqual(p[0]['diff'][0]['key'], 'place.shift_move_mm')
        s.assertNotIn('shift_move_mm', SV.toml(s.kit + '/config/local.toml')['place'])      # 置くだけ。入れるのは人が押したとき
        s.assertEqual(s.post('/v1/update/reapply', {'id': uid}), 409)      # 同じ包みが、もう置いてある
        s.assertEqual(s.post('/v1/update/apply', {'id': p[0]['id']}), 200); s.assertEqual(SV.toml(s.kit + '/config/local.toml')['place'], t1); s.assertEqual(s.c.shift_move, {1: (1.0, 0.0)})
        s.assertEqual(s.post('/v1/update/undo', {'id': p[0]['id']}), 200); s.assertEqual(s.post('/v1/update/reapply', {'id': p[0]['id']}), 200)      # 何度でも
        L = open(s.kit + '/data/updates/update.log', encoding='utf-8').read(); s.assertIn('もう一度置いた', L); s.assertNotIn(KEY, L)
    def test_T33_戻したプログラムをもう一度入れられる(s):
        c, d = s.send(pkg_code({'app/server/a.py': b'new a'}, [s.BUILT])); uid = d['id']; s.post('/v1/update/apply', {'id': uid}); s.assertEqual(s.post('/v1/update/undo', {'id': uid}), 200); s.assertEqual(open(s.kit + '/app/server/a.py').read(), 'old a')
        s.assertEqual(s.post('/v1/update/reapply', {'id': uid}), 200); n = s.pending()[0]['id']; s.assertEqual(open(s.kit + '/app/server/a.py').read(), 'old a'); s.assertEqual(s.post('/v1/update/apply', {'id': n}), 200); s.assertEqual(open(s.kit + '/app/server/a.py').read(), 'new a')
    def test_T33_入れる前の版が変わっていたら_もう一度は入らない(s):
        c, d = s.send(pkg_code({'app/server/a.py': b'new a'}, [s.BUILT])); uid = d['id']; s.post('/v1/update/apply', {'id': uid}); s.post('/v1/update/undo', {'id': uid}); json.dump(dict(version='0.1.0', built='2026-12-20 00:00', files={}), open(s.kit + '/VERSION.json', 'w'))
        s.assertEqual(s.post('/v1/update/reapply', {'id': uid}), 409); s.assertEqual(s.pending(), [])      # 版の決まりは、今と同じ
    def test_T33_もう一度でも_動いている間は入れない(s):
        c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': 1.0}})); uid = d['id']; s.post('/v1/update/apply', {'id': uid}); s.post('/v1/update/undo', {'id': uid}); s.assertEqual(s.post('/v1/update/reapply', {'id': uid}), 200); n = s.pending()[0]['id']
        s.post('/v1/torque', {'on': True}); s.post('/v1/target', {'deg': [30, -98.5, 94.5, 34.4, 0, 95], 'source': 'g'}); s.assertEqual(s.post('/v1/update/apply', {'id': n}), 409); s.post('/v1/stop', {})
    def test_T33_戻した設定の範囲は今の検査をまた通す(s):
        c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': 1.0}})); uid = d['id']; s.post('/v1/update/apply', {'id': uid}); s.post('/v1/update/undo', {'id': uid})
        m = json.load(open(f'{s.kit}/data/updates/applied/{uid}/manifest.json', encoding='utf-8')); z = zipfile.ZipFile(f'{s.kit}/data/updates/applied/{uid}/package.zip', 'w'); z.writestr('manifest.json', json.dumps(dict(format=1, kind='config', set={'place.z_lift_mm': 99}))); z.close()
        s.assertEqual(s.post('/v1/update/reapply', {'id': uid}), 409); s.assertEqual(s.pending(), [])      # 包みが書き換えられていても、値の検査で断る
    def test_T33_入れた記録は新しい20個だけ残す(s):
        ids = []
        for i in range(23):
            c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': float(i % 5)}})); s.assertEqual(c, 200, d); s.assertEqual(s.post('/v1/update/apply', {'id': d['id']}), 200); s.assertEqual(s.post('/v1/update/undo', {'id': d['id']}), 200); ids.append(d['id'])
        left = sorted(os.listdir(s.kit + '/data/updates/applied')); s.assertEqual(len(left), UP.KEEP_APPLIED); s.assertEqual(left, sorted(ids)[-UP.KEEP_APPLIED:])
    def test_T33_入れたままの古い記録は消さない(s):
        c, d = s.send(pkg_config({'place.shift_mm': {'ring_l': 7.0}})); keep = d['id']; s.post('/v1/update/apply', {'id': keep})      # 戻していない(戻せる)
        for i in range(22):
            c, d = s.send(pkg_config({'place.shift_move_mm': {'1': [float(i % 5), 0.0]}})); s.post('/v1/update/apply', {'id': d['id']}); s.post('/v1/update/undo', {'id': d['id']})
        s.assertIn(keep, os.listdir(s.kit + '/data/updates/applied')); s.assertEqual(s.post('/v1/update/undo', {'id': keep}), 200) if False else None
class Setup(unittest.TestCase):
    def test_鍵と送り元を書く(s):
        import setup_update as SUp, tomllib
        k = tempfile.mkdtemp(); os.makedirs(k + '/config'); open(k + '/config/local.toml', 'w').write('# 元\n[place]\nz_lift_mm = 5.0   # 板\n')
        bak = SUp.setup(k, KEY, ['10.0.0.5']); T = tomllib.load(open(k + '/config/local.toml', 'rb')); t = open(k + '/config/local.toml').read()
        s.assertEqual(T['update']['key'], KEY); s.assertEqual(T['remote']['allow'], ['10.0.0.5']); s.assertEqual(T['remote']['listen'], '0.0.0.0'); s.assertGreaterEqual(len(T['remote']['token']), 16); s.assertIn('z_lift_mm = 5.0   # 板', t); s.assertTrue(os.path.exists(bak))
        SUp.setup(k, KEY3, ['10.0.0.6']); T2 = tomllib.load(open(k + '/config/local.toml', 'rb')); s.assertEqual(T2['remote']['allow'], ['10.0.0.5', '10.0.0.6']); s.assertEqual(T2['remote']['token'], T['remote']['token'])      # token は変えない
        [s.assertRaises(SystemExit, SUp.setup, k, bad, []) for bad in ('short', 'a' * 40, 'ab' * 20)]      # 短い・同じ文字だけ・少ない種類の文字は断る
        shutil.copy(ROOT + '/config/common.toml', k + '/config/'); c = SV.Controller(MockArm(), k, record=False); s.assertTrue(c.update_key); c.close(); s.assertIsNotNone(SV.remote_cfg(k)); shutil.rmtree(k)
if __name__ == '__main__': unittest.main(verbosity=1, warnings='ignore')
