"""更新の送り込み(2026-12-14 T25)。制御用 PC が、ほかの PC から署名つきの包みを受け取り、「置いておく」→ 人が「入れる」を押したときだけ入れる → 元へ戻せる、までの部品。
標準ライブラリだけ。腕にも HTTP にも触らない(server.py が呼ぶ)。
包み = zip。中に manifest.json と、プログラムの更新なら files/<道>。種類は 2 つ:
  code   {"format":1,"kind":"code","from":["2026-12-13 16:29",…],"to":"…","files":{道: sha256},"delete":[道…],"note":""}  入れてよい道は app/ の中・config/common.toml・VERSION.json だけ
  config {"format":1,"kind":"config","set":{"place.pick_shift_move_mm":{…},…},"note":""}                                     local.toml の「節.キー」だけ。許すキーの一覧は CONFIG_KEYS
署名: X-So101-Ts(秒)・X-So101-Nonce(一度きりの番号)・X-So101-Sig = HMAC-SHA256(鍵, Ts + "\\n" + Nonce + "\\n" + 本体)の 16 進。鍵は local.toml の [update] key。鍵は記録・ログ・返事に出さない"""
import contextlib, hashlib, hmac, io, json, os, re, shutil, stat, time, zipfile
MAX_BYTES = 20 * 1024 * 1024        # 受け取る包みの大きさの上限
MAX_UNZIPPED = 120 * 1024 * 1024    # 展開後の合計の上限(zip 爆弾)
MAX_MEMBERS = 3000
SKEW = 300                          # 時刻の印が、今からこの秒数より離れていたら断る
MAX_PENDING = 5
KEEP_APPLIED = 20      # 入れた記録(包み・写し)を、新しいものから残す数。戻した更新の古いものから消す(戻せる記録は消さない)
CODE_FILES = ('config/common.toml', 'VERSION.json')
# local.toml に送り込みで書いてよいキー(節.キー)。server.py の validate_local が、読み込みと同じ検査をする。remote・update・cameras・calib.poses などは入れない
CONFIG_KEYS = ('place.z_lift_mm', 'place.shift_mm', 'place.grip_range_deg', 'place.hold_above_rod_s', 'place.descend_rate', 'place.shift_move_mm', 'place.pick_lift_mm', 'place.pick_lift_piece_mm', 'place.pick_shift_move_mm', 'place.pick_close_move', 'place.regrasp_g_th_deg', 'place.regrasp_max', 'place.regrasp_lift_mm', 'place.regrasp_shift_mm', 'place.place_grip_jump_deg', 'place.search_load_pct', 'place.search_lift_mm', 'place.search_hit_s', 'place.search_follow_deg', 'place.search_dirs_mm', 'place.search_pan_first', 'place.search_rate_mm_s', 'place.search_probe_mm', 'place.search_max_s',
               'safety.place_load_pct', 'safety.place_follow_deg', 'safety.place_backoff_mm', 'calib.pan_zero_deg')
RESTART_KEYS = ('place.z_lift_mm',)      # 読み直しでは効かない(トルクが入ったまま変えると、送る角度がとぶ)。起動し直したときに効く。calib.pan_zero_deg は T28 から外した(サーバーが、OFF ならすぐ・HOLD ならゆっくり効かせる)
WIN_RESERVED = {'CON', 'PRN', 'AUX', 'NUL', 'CLOCK$'} | {f'COM{i}' for i in range(10)} | {f'LPT{i}' for i in range(10)}
REDACTED = '(伏せた)'      # 写しの中の鍵の代わり(R5)
class UpdateError(Exception):
    def __init__(s, code, msg): super().__init__(msg); s.code = code
def sign(key, ts, nonce, body):
    if isinstance(key, str): key = key.encode()
    return hmac.new(key, f'{ts}\n{nonce}\n'.encode() + body, hashlib.sha256).hexdigest()
def verify_request(key, ts, nonce, sig, body, now, nonce_file, skew=SKEW, max_bytes=MAX_BYTES):
    """署名・時刻・番号・大きさを確かめる。通ったら番号を覚える(同じ包みを 2 度受けない)。だめなら UpdateError(HTTP の番号, 理由)"""
    if not key: raise UpdateError(403, '受け付けていない(この PC の local.toml に [update] key が無い)')
    if len(body) > max_bytes: raise UpdateError(413, '大きすぎる')
    if not (isinstance(nonce, str) and re.fullmatch(r'[0-9A-Za-z]{16,64}', nonce)): raise UpdateError(400, '番号の形が違う')
    try: t = int(ts)
    except (TypeError, ValueError): raise UpdateError(400, '時刻の印の形が違う')
    if abs(now - t) > skew: raise UpdateError(403, f'時刻の印が古い(または未来)。2 台の PC の時計を確かめる({abs(now - t):.0f} 秒ずれ)')
    if not (isinstance(sig, str) and hmac.compare_digest(sig.lower().encode(), sign(key, ts, nonce, body).encode())): raise UpdateError(403, '署名が合わない')
    seen = {}
    if os.path.exists(nonce_file):
        try:
            with open(nonce_file, encoding='utf-8') as f: seen = json.load(f)
            if not isinstance(seen, dict): raise ValueError('形が違う')
        except (OSError, ValueError): raise UpdateError(403, '番号の記録(data/updates/nonces.json)が読めない。再送を見分けられないので、受け取らない。ファイルを消すか直してから(消すと、5 分以内の包みを 1 度だけ再送できてしまう)')      # R3: 閉じる側に倒す
    seen = {k: v for k, v in seen.items() if now - v <= 2 * skew}
    if nonce in seen: raise UpdateError(409, '同じ包みはもう受け取った(再送)')
    seen[nonce] = now; os.makedirs(os.path.dirname(nonce_file), exist_ok=True)
    with open(nonce_file + '.tmp', 'w', encoding='utf-8') as f: json.dump(seen, f)
    os.replace(nonce_file + '.tmp', nonce_file)
def safe_path(p):
    """包みの中の道を確かめる。入れてよいのは app/ の中・config/common.toml・VERSION.json だけ。絶対の道・..・\\・local.toml・data・arms は断る"""
    if not isinstance(p, str) or not p or '\\' in p or '\x00' in p or p.startswith('/') or re.match(r'^[A-Za-z]:', p): raise UpdateError(400, f'道がおかしい: {p!r}')
    parts = p.split('/')
    if any(x in ('', '.', '..') for x in parts): raise UpdateError(400, f'道がおかしい: {p!r}')
    if len(p) > 200 or any(len(x) > 100 for x in parts): raise UpdateError(400, f'道が長すぎる: {p[:60]!r}')
    for x in parts:      # R4: Windows で別の意味になる形(末尾の . と空白、予約名、使えない文字、: による別ストリーム)
        if x[-1] in '. ' or x[0] == ' ' or any(ord(c) < 32 or c in '<>:"|?*' for c in x) or x.split('.')[0].upper() in WIN_RESERVED: raise UpdateError(400, f'Windows で別の意味になる道: {p!r}')
    low = [x.lower() for x in parts]
    if 'local.toml' in low or 'data' in low[:1] or 'arms' in low or any(x.startswith('local.toml') for x in low): raise UpdateError(400, f'入れてはいけない道: {p}')
    if not (parts[0] == 'app' and len(parts) > 1) and p not in CODE_FILES: raise UpdateError(400, f'入れてよい道(app/・config/common.toml・VERSION.json)の外: {p}')
    return p
def parse(body):
    """包み(zip の中身のバイト列)を読んで確かめる。(manifest, {道: バイト列}) を返す。形・道・ハッシュ・大きさをすべて確かめる"""
    try: z = zipfile.ZipFile(io.BytesIO(body))
    except zipfile.BadZipFile: raise UpdateError(400, 'zip ではない')
    infos = z.infolist()
    if len(infos) > MAX_MEMBERS or sum(i.file_size for i in infos) > MAX_UNZIPPED: raise UpdateError(413, '展開すると大きすぎる')
    try: man = json.loads(z.read('manifest.json').decode('utf-8'))
    except (KeyError, ValueError): raise UpdateError(400, 'manifest.json が無いか読めない')
    if not isinstance(man, dict) or man.get('format') != 1 or man.get('kind') not in ('code', 'config'): raise UpdateError(400, 'manifest の形が違う')
    files = {}
    if man['kind'] == 'config':
        if len(infos) != 1: raise UpdateError(400, '設定の包みに、ほかのファイルがある')
        s = man.get('set')
        if not isinstance(s, dict) or not s: raise UpdateError(400, '設定の包みに set が無い')
        bad = [k for k in s if k not in CONFIG_KEYS]
        if bad: raise UpdateError(400, f'許していないキー: {", ".join(map(str, bad))}')
        return man, files
    names = {i.filename for i in infos if not i.is_dir()} - {'manifest.json'}
    fm = man.get('files'); dl = man.get('delete', [])
    if not isinstance(fm, dict) or not isinstance(dl, list) or not isinstance(man.get('from'), list) or not man['from'] or not all(isinstance(x, str) for x in man['from']) or not isinstance(man.get('to'), str): raise UpdateError(400, 'manifest の files・delete・from・to の形が違う')
    for p in list(fm) + list(dl): safe_path(p)
    if names != {'files/' + p for p in fm}: raise UpdateError(400, 'manifest の files と、zip の中身が合わない')
    if set(fm) & set(dl): raise UpdateError(400, 'files と delete に同じ道がある')
    for p, h in fm.items():
        b = z.read('files/' + p)
        if hashlib.sha256(b).hexdigest() != h: raise UpdateError(400, f'ハッシュが合わない: {p}')
        files[p] = b
    return man, files
def read_built(kit):
    try:
        with open(os.path.join(kit, 'VERSION.json'), encoding='utf-8') as f: return json.load(f).get('built', '')
    except (OSError, ValueError): return ''
def check_from(man, kit):
    b = read_built(kit)
    if b not in man['from']: raise UpdateError(409, f'入れる前の版が合わない(今 {b or "不明"}、包みは {", ".join(man["from"])} から)')
def _dir(kit, *a): return os.path.join(kit, 'data', 'updates', *a)
def log(kit, event, uid='', detail=''):
    """入れた・断った・戻した、を data/updates/update.log に 1 行ずつ残す(鍵は書かない)"""
    os.makedirs(_dir(kit), exist_ok=True)
    with open(_dir(kit, 'update.log'), 'a', encoding='utf-8') as f: f.write(f'{time.strftime("%Y-%m-%d %H:%M:%S")}\t{event}\t{uid}\t{str(detail).replace(chr(10), " ")[:300]}\n')
def store_pending(kit, body, man, now):
    os.makedirs(_dir(kit, 'pending'), exist_ok=True)
    if len([x for x in os.listdir(_dir(kit, 'pending')) if os.path.isdir(_dir(kit, 'pending', x))]) >= MAX_PENDING: raise UpdateError(409, f'置いてある包みが {MAX_PENDING} 個ある。先に入れるか捨てる')
    h = hashlib.sha256(body).hexdigest()[:8]; t = int(now)
    while True:      # 入れた記録・置いてある包みと、番号が重ならないように(もう一度入れるとき、同じ包みが同じ秒に来うる)
        uid = time.strftime('%Y%m%d_%H%M%S', time.localtime(t)) + '_' + h; d = _dir(kit, 'pending', uid)
        if not os.path.exists(d) and not os.path.exists(_dir(kit, 'applied', uid)): break
        t += 1
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, 'package.zip'), 'wb') as f: f.write(body)
    with open(os.path.join(d, 'manifest.json'), 'w', encoding='utf-8') as f: json.dump(man, f, ensure_ascii=False, indent=1)
    return uid
def _load(kit, where, uid):
    if not re.fullmatch(r'[0-9]{8}_[0-9]{6}_[0-9a-f]{8}', uid or ''): raise UpdateError(404, '包みの番号が違う')
    d = _dir(kit, where, uid)
    if not os.path.isdir(d): raise UpdateError(404, '無い')
    with open(os.path.join(d, 'manifest.json'), encoding='utf-8') as f: return d, json.load(f)
def list_dir(kit, where):
    out = []; base = _dir(kit, where)
    for x in sorted(os.listdir(base)) if os.path.isdir(base) else []:
        try: d, man = _load(kit, where, x)
        except (UpdateError, OSError, ValueError): continue
        out.append(dict(id=x, kind=man.get('kind'), note=man.get('note', ''), summary=man.get('_summary') or man))
    return out
# ---- local.toml の書き換え(T24 の save_pan_zero を、複数のキー・どんな値にも広げたもの) ----
def toml_val(v):
    if isinstance(v, bool): return 'true' if v else 'false'
    if isinstance(v, int): return str(v)
    if isinstance(v, float):
        if v != v or v in (float('inf'), float('-inf')): raise UpdateError(400, '数が有限でない')
        return repr(v)
    if isinstance(v, str): return json.dumps(v, ensure_ascii=False)
    if isinstance(v, list): return '[' + ', '.join(toml_val(x) for x in v) + ']'
    if isinstance(v, dict): return '{' + ', '.join((k if re.fullmatch(r'[A-Za-z0-9_-]+', k) else json.dumps(k, ensure_ascii=False)) + ' = ' + toml_val(x) for k, x in v.items()) + '}'
    raise UpdateError(400, f'書けない値: {v!r}')
def _balanced(line):
    d = 0; q = None
    for ch in line.split('#')[0] if '"' not in line else line:
        if q: q = None if ch == q else q
        elif ch in '"\'': q = ch
        elif ch in '[{': d += 1
        elif ch in ']}': d -= 1
    return d == 0
def rewrite(text, sets):
    """local.toml の本文 text の、sets = {"節.キー": 値} の行だけを書き換える(無ければ足す)。ほかの行・コメント・改行はそのまま。書き換える行が複数行の値なら ValueError"""
    nl = '\r\n' if '\r\n' in text else '\n'; lines = text.split(nl) if text else []
    for key, val in sets.items():
        sec, k = key.split('.', 1); new = f'{k} = {toml_val(val)}'; cur = None; at = None; done = False
        for i, ln in enumerate(lines):
            m = re.match(r'^\s*\[([^\[\]]+)\]\s*(#.*)?$', ln)
            if m: cur = m.group(1).strip(); at = i if cur == sec else at; continue
            if cur == sec and re.match(r'^\s*' + re.escape(k) + r'\s*=', ln):
                if not _balanced(ln): raise UpdateError(409, f'{key} が複数行の値。手で直してください')
                lines[i] = new; done = True; break
        if not done:
            if at is not None: lines.insert(at + 1, new)
            else: lines += ([''] if lines and lines[-1] != '' else []) + [f'[{sec}]', new, '']
    out = nl.join(lines)
    return out if out.endswith(nl) else out + nl
def redact(text):
    """[update] の key の値を伏せ字にする(写しの中に、鍵を残さない)。ほかの行はそのまま"""
    nl = '\r\n' if '\r\n' in text else '\n'; cur = None; out = []
    for ln in text.split(nl):
        m = re.match(r'^\s*\[([^\[\]]+)\]\s*(#.*)?$', ln)
        if m: cur = m.group(1).strip()
        elif cur == 'update' and re.match(r'^\s*key\s*=', ln): ln = f'key = "{REDACTED}"'
        out.append(ln)
    return nl.join(out)
def write_backup(src, dst):
    """src の写しを dst に取る。鍵は伏せる。BOM・改行はそのまま"""
    with open(src, 'rb') as f: raw = f.read()
    with open(dst, 'wb') as f: f.write(redact(raw.decode('utf-8')).encode('utf-8'))
@contextlib.contextmanager
def writable(path):
    """読み取り専用の印が付いているファイルへ書けるように、一時的に印を外し、終わったら(失敗しても)元に戻す(Windows で、置き換えが PermissionError になった件)"""
    mode = None
    if os.path.exists(path):
        mode = os.stat(path).st_mode
        if not mode & stat.S_IWRITE: os.chmod(path, mode | stat.S_IWRITE)
        else: mode = None
    try: yield
    finally:
        if mode is not None and os.path.exists(path):
            try: os.chmod(path, mode)
            except OSError: pass
def backup_name(kit):
    base = os.path.join(kit, 'config', 'local.toml.bak_' + time.strftime('%Y%m%d_%H%M%S')); b = base; n = 1
    while os.path.exists(b): n += 1; b = f'{base}_{n}'
    return b
def set_local(kit, sets, toml_load):
    """sets を local.toml に書く。書く前に local.toml.bak_日時 へ写しを取る。書いたあと読み直して全部の値が一致するか確かめ、違えば写しから戻す。写しの道(無ければ None)を返す。
    toml_load = 道 → dict(server.py の toml)"""
    lf = os.path.join(kit, 'config', 'local.toml'); bak = None; raw = None
    if os.path.exists(lf):
        with open(lf, 'rb') as f: raw = f.read()
        bak = backup_name(kit); write_backup(lf, bak)      # 写しでは鍵を伏せる(R5)
    bom = raw is not None and raw.startswith(b'\xef\xbb\xbf'); text = raw.decode('utf-8-sig') if raw is not None else ''
    out = rewrite(text, sets); tmp = lf + '.tmp'; os.makedirs(os.path.dirname(lf), exist_ok=True)
    try:
        with writable(lf):
            try:
                with open(tmp, 'wb') as f: f.write((b'\xef\xbb\xbf' if bom else b'') + out.encode('utf-8'))
                os.replace(tmp, lf)
                got = toml_load(lf)
                for key, val in sets.items():
                    sec, k = key.split('.', 1)
                    if got.get(sec, {}).get(k) != val: raise ValueError(f'{key}: 書いた値が読み直すと違う')
            except (ValueError, OSError) as e:
                if raw is not None:
                    with open(lf, 'wb') as f: f.write(raw)
                elif os.path.exists(lf): os.remove(lf)
                raise UpdateError(409, f'local.toml に書けなかった(元に戻した): {e}')
    finally:
        if os.path.exists(tmp):      # 鍵の入った一時ファイルを、どんな失敗でも残さない
            try: os.remove(tmp)
            except OSError: pass
    return bak
def get_local(kit, key, toml_load):
    lf = os.path.join(kit, 'config', 'local.toml')
    if not os.path.exists(lf): return None
    sec, k = key.split('.', 1); return toml_load(lf).get(sec, {}).get(k)
# ---- プログラムの更新を入れる・戻す ----
def _sha(path):
    with open(path, 'rb') as f: return hashlib.sha256(f.read()).hexdigest()
def _rm(f):
    try:
        if os.path.isfile(f): os.remove(f)
    except OSError: pass
def apply_code(kit, uid, man, files):
    """app/ の中・config/common.toml・VERSION.json を入れる。入れる前に、上書き・消すファイルを data/updates/applied/<番号>/backup/ に写す。途中で失敗したら、写しから戻し、置いた .new も消す(R1)。
    使われていて置き換えられないファイル(Windows で動いている so101_gui.exe など)は <道>.new に置き、入れた記録(staged)に載せる。起動し直すとき finish_update.py が、記録に載っていて、まだ戻していない更新の .new だけを置き換える。
    返す: (起動し直しが要るか, 置き換えられなかった道の一覧)"""
    check_from(man, kit); ad = _dir(kit, 'applied', uid); bk = os.path.join(ad, 'backup'); os.makedirs(bk, exist_ok=True); done = []; created = []; staged = []; staged_delete = []
    try:
        for p in list(files) + list(man.get('delete', [])):
            f = os.path.join(kit, *p.split('/'))
            if os.path.isfile(f): os.makedirs(os.path.dirname(os.path.join(bk, *p.split('/'))), exist_ok=True); shutil.copy2(f, os.path.join(bk, *p.split('/')))
            else: created.append(p)
        order = [p for p in files if p != 'VERSION.json'] + (['VERSION.json'] if 'VERSION.json' in files else [])      # VERSION.json は最後
        for p in order:
            f = os.path.join(kit, *p.split('/')); os.makedirs(os.path.dirname(f), exist_ok=True); tmp = f + '.new'
            with open(tmp, 'wb') as g: g.write(files[p])
            try: os.replace(tmp, f)
            except PermissionError: staged.append(p); continue      # 使われている。.new のまま残す(記録に載せる)
            done.append(p)
        for p in man.get('delete', []):
            f = os.path.join(kit, *p.split('/'))
            if os.path.isfile(f):
                try: os.remove(f); done.append(p)
                except PermissionError: staged_delete.append(p)
    except Exception:
        for p in files: _rm(os.path.join(kit, *p.split('/')) + '.new')      # R1: 失敗した更新の .new を残さない
        restore_code(kit, ad, created, only=done); raise
    info = dict(id=uid, kind='code', from_built=man['from'], to=man['to'], at=time.strftime('%Y-%m-%d %H:%M:%S'), files=sorted(files), delete=man.get('delete', []), created=created, staged=staged, staged_delete=staged_delete, manifest=man)
    with open(os.path.join(ad, 'manifest.json'), 'w', encoding='utf-8') as f: json.dump(info, f, ensure_ascii=False, indent=1)
    return bool(files or man.get('delete')), staged
def restore_code(kit, ad, created, only=None):
    """写しから戻す。only があれば、その道だけ。使われていて戻せないファイルは <道>.new に置き、その道の一覧を返す(戻した記録 restore_staged に載せる)"""
    bk = os.path.join(ad, 'backup'); staged = []
    for d, _, fs in os.walk(bk):
        for n in fs:
            src = os.path.join(d, n); rel = os.path.relpath(src, bk); relp = rel.replace(os.sep, '/')
            if only is not None and relp not in only: continue
            dst = os.path.join(kit, rel); os.makedirs(os.path.dirname(dst), exist_ok=True)
            try: shutil.copy2(src, dst)
            except PermissionError: shutil.copy2(src, dst + '.new'); staged.append(relp)      # 使われている。起動し直すときに置き換わる
    for p in created:
        if only is not None and p not in only: continue
        _rm(os.path.join(kit, *p.split('/')))
    return staged
def undo_code(kit, uid):
    """入れる前に戻す(写しから)。あとから別の更新を入れていたら、そちらを先に戻す。入れたときに置いた .new は消す(R1)"""
    ad, info = _load(kit, 'applied', uid)
    if info.get('kind') != 'code' or info.get('undone'): raise UpdateError(409, '戻せない(プログラムの更新でない、または戻し済み)')
    later = [x for x in list_dir(kit, 'applied') if x['id'] > uid and x['kind'] == 'code' and not _undone(kit, x['id'])]
    if later: raise UpdateError(409, f'あとから入れた更新({later[0]["id"]})を先に戻す')
    for p in info.get('staged', []): _rm(os.path.join(kit, *p.split('/')) + '.new')      # 戻したのに、起動のとき入ってしまわないように
    info['restore_staged'] = restore_code(kit, ad, info.get('created', [])); info['undone'] = time.strftime('%Y-%m-%d %H:%M:%S')
    with open(os.path.join(ad, 'manifest.json'), 'w', encoding='utf-8') as f: json.dump(info, f, ensure_ascii=False, indent=1)
    return info
def reapply_body(kit, uid):
    """戻した更新の包み(zip のバイト列)を返す。入れたままのもの・包みが無いものは断る。同じ包みが、もう置いてあれば断る"""
    ad, info = _load(kit, 'applied', uid)
    if not info.get('undone'): raise UpdateError(409, '入れてある。もう一度入れるには、先に「元へ戻す」')
    pk = os.path.join(ad, 'package.zip')
    if not os.path.isfile(pk): raise UpdateError(409, '包みが残っていない(古くなって消えた)。もう一度送ってもらう')
    with open(pk, 'rb') as f: body = f.read()
    sha = hashlib.sha256(body).hexdigest()
    for x in list_dir(kit, 'pending'):
        try:
            with open(_dir(kit, 'pending', x['id'], 'package.zip'), 'rb') as f:
                if hashlib.sha256(f.read()).hexdigest() == sha: raise UpdateError(409, '同じ包みが、もう置いてある')
        except OSError: pass
    return body
def prune_applied(kit, keep=KEEP_APPLIED):
    """入れた記録が keep 個を超えたら、古い順に消す。ただし、戻していない記録(「元へ戻す」に写しが要る)と、起動し直しで置き換える .new が残る記録は消さない。消した番号の一覧を返す"""
    base = _dir(kit, 'applied'); ids = sorted(x for x in os.listdir(base) if os.path.isdir(os.path.join(base, x))) if os.path.isdir(base) else []; gone = []
    for x in ids[:max(len(ids) - keep, 0)]:
        try:
            with open(os.path.join(base, x, 'manifest.json'), encoding='utf-8') as f: info = json.load(f)
        except (OSError, ValueError): info = {}
        if info.get('undone') and not info.get('restore_staged') and not info.get('staged'): shutil.rmtree(os.path.join(base, x), ignore_errors=True); gone.append(x)
    return gone
def _undone(kit, uid):
    try: return bool(_load(kit, 'applied', uid)[1].get('undone'))
    except (UpdateError, OSError, ValueError): return True
def undo_config(kit, uid, toml_load):
    ad, info = _load(kit, 'applied', uid)
    if info.get('kind') != 'config' or info.get('undone'): raise UpdateError(409, '戻せない(設定の更新でない、または戻し済み)')
    lf = os.path.join(kit, 'config', 'local.toml'); cur = _sha(lf) if os.path.exists(lf) else ''
    if cur != info.get('after_sha'): raise UpdateError(409, '入れた後に local.toml が変わっている。戻すと、その後の変更も消える。手で直してください')
    before = os.path.join(ad, 'local.toml.before')
    key = (toml_load(lf).get('update') or {}).get('key') if os.path.exists(lf) else None      # 今の鍵(戻しても、これを残す。R5)
    if os.path.exists(before):
        bak = backup_name(kit); write_backup(lf, bak)
        with open(before, 'rb') as f: raw = f.read()
        txt = raw.decode('utf-8-sig'); txt = rewrite(txt, {'update.key': key}) if key else txt
        with writable(lf):
            with open(lf, 'wb') as f: f.write((b'\xef\xbb\xbf' if raw.startswith(b'\xef\xbb\xbf') else b'') + txt.encode('utf-8'))
    else:
        with writable(lf): os.remove(lf)      # 入れる前は local.toml が無かった
    info['undone'] = time.strftime('%Y-%m-%d %H:%M:%S')
    with open(os.path.join(ad, 'manifest.json'), 'w', encoding='utf-8') as f: json.dump(info, f, ensure_ascii=False, indent=1)
    return info
def apply_config(kit, uid, man, toml_load):
    """設定の更新を入れる。入れる前の local.toml を applied/<番号>/local.toml.before に写し、入れた後のハッシュを覚える(戻すとき、その後の変更が無いか確かめるため)"""
    ad = _dir(kit, 'applied', uid); os.makedirs(ad, exist_ok=True); lf = os.path.join(kit, 'config', 'local.toml')
    diff = [(k, get_local(kit, k, toml_load), v) for k, v in man['set'].items()]
    if os.path.exists(lf): write_backup(lf, os.path.join(ad, 'local.toml.before'))      # 鍵は伏せる(R5)
    bak = set_local(kit, dict(man['set']), toml_load)
    info = dict(id=uid, kind='config', at=time.strftime('%Y-%m-%d %H:%M:%S'), diff=[dict(key=k, before=b, after=a) for k, b, a in diff], backup=os.path.basename(bak) if bak else '', after_sha=_sha(lf), manifest=man)
    with open(os.path.join(ad, 'manifest.json'), 'w', encoding='utf-8') as f: json.dump(info, f, ensure_ascii=False, indent=1)
    return info
def summary(kit, man, toml_load, files=None):
    """GUI に見せる中身。プログラム: 変わるファイルと版。設定: 「キー: 前の値 → 新しい値」"""
    if man['kind'] == 'config': return dict(kind='config', note=man.get('note') or '', diff=[dict(key=k, before=get_local(kit, k, toml_load), after=v, restart=k in RESTART_KEYS) for k, v in man['set'].items()])
    return dict(kind='code', note=man.get('note') or '', from_built=man['from'], to=man['to'] or '', now=read_built(kit), files=sorted(man['files']), delete=man.get('delete', []))

def finish_staged(kit):
    """前の更新で、使われていて置き換えられず <道>.new に置いたファイルを、置き換える。**入れた記録(data/updates/applied/*/manifest.json)に載っていて、まだ戻していない更新の .new だけ**(戻した更新は、戻したときに置いた .new = 古い版だけ)。
    記録に無い .new・app/ の外は触らない(R1)。置き換えた道の一覧を返す"""
    done = []; base = _dir(kit, 'applied')
    for x in sorted(os.listdir(base)) if os.path.isdir(base) else []:
        mf = os.path.join(base, x, 'manifest.json')
        try:
            with open(mf, encoding='utf-8') as f: info = json.load(f)
        except (OSError, ValueError): continue
        if info.get('kind') != 'code': continue
        want = info.get('restore_staged', []) if info.get('undone') else info.get('staged', []); left = []
        for rel in want:
            try: safe_path(rel)
            except UpdateError: continue
            f = os.path.join(kit, *rel.split('/')) + '.new'
            if not os.path.isfile(f): continue
            try: os.replace(f, f[:-4]); done.append(rel)
            except OSError: left.append(rel)
        if not info.get('undone'):
            for rel in info.get('staged_delete', []):
                try: safe_path(rel); os.remove(os.path.join(kit, *rel.split('/'))); done.append(rel)
                except (UpdateError, OSError): pass
            info['staged_delete'] = []
        info['staged' if not info.get('undone') else 'restore_staged'] = left
        with open(mf, 'w', encoding='utf-8') as f: json.dump(info, f, ensure_ascii=False, indent=1)
    return done
