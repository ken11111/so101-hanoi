"""(T25)制御用 PC で、更新の送り込みの鍵と、受け付ける PC を local.toml に書く(最初の 1 回だけ、人が行う)。
  app\\python\\python.exe app\\server\\setup_update.py <kit のフォルダ> [--allow 送り元の IP]…
鍵は、実行すると聞かれるので貼り付ける(32 文字以上。送り元の PC の ~/.config/so101_update.toml の key と同じもの)。引数や画面には出さない。書く前に local.toml.bak_日時 に写しを取る。
[remote] が無ければ、listen = "0.0.0.0"・allow = [送り元の IP]・token(自動)を足す。[remote] が既にあれば、allow に足すだけ。実行したら、制御サーバーを起動し直す"""
import getpass, os, secrets, sys, tomllib
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import updater as UP
def toml_load(p):
    with open(p, encoding='utf-8-sig') as f: return tomllib.loads(f.read())
def setup(kit, key, allow):
    if len(key) < 32 or len(set(key)) < 12: raise SystemExit('鍵は 32 文字以上で、12 種類以上の文字を含むこと(送り元の ~/.config/so101_update.toml の key をそのまま貼る)')
    lf = os.path.join(kit, 'config', 'local.toml'); cur = toml_load(lf) if os.path.exists(lf) else {}; r = dict(cur.get('remote', {})); sets = {'update.key': key}
    al = list(r.get('allow', [])) + [a for a in allow if a not in r.get('allow', [])]
    if allow or r:
        if not al: raise SystemExit('--allow に、送り元の IP を 1 つ以上')
        sets.update({'remote.allow': al, 'remote.listen': r.get('listen', '0.0.0.0'), 'remote.token': r.get('token') or secrets.token_hex(12)})
    return UP.set_local(kit, sets, toml_load)
if __name__ == '__main__':
    a = sys.argv[1:]; kit = os.path.abspath(a[0]) if a else None
    if not kit or not os.path.isdir(os.path.join(kit, 'config')): raise SystemExit('使い方: setup_update.py <kit のフォルダ> [--allow IP]…')
    allow = [a[i + 1] for i, x in enumerate(a) if x == '--allow' and i + 1 < len(a)]
    key = getpass.getpass('鍵を貼り付けて Enter(画面には出ません): ').strip(); bak = setup(kit, key, allow)
    print('local.toml に書きました。' + (f'写し: {os.path.basename(bak)}。' if bak else '') + '制御サーバーを起動し直してください。')
    lf = os.path.join(kit, 'config', 'local.toml'); tk = (toml_load(lf).get('remote') or {}).get('token')
    if tk: print(f'\n[remote] の token(状態を読むための合言葉): {tk}\n  → 送り元の PC の ~/.config/so101_update.toml の token = "…" に書いてください(または ~/.so101_token に 1 行で)。--status と --code が、これで制御用 PC の状態を読みます。')
