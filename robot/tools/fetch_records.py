#!/usr/bin/env python3
"""計測用の PC の制御サーバーから、記録(data\\<日時>)をこの PC へ写す(2026-12-13)。標準ライブラリだけ。腕には触らない(読み取りだけ)
  python3 tools/fetch_records.py --host <計測用の PC の IP> [--list] [--name 20261213_094248 …|--latest|--all] [--out <フォルダ>] [--update]
合言葉は、環境変数 SO101_TOKEN か ~/.so101_token(1 行)。計測用の PC の config\\local.toml の [remote] token と同じ値。
- 無いファイルだけを写す。もう同じ大きさのファイルがあれば飛ばす。
- 大きさが違うファイルは、写さずに知らせる(--update のときだけ、古い方を <名前>.old_<日時> に変えて残してから写す)。
- 書いている途中の記録(中のファイルが 60 秒以内に変わった)は飛ばす(--update でも)。_data は data の直下のファイル(stand_check_*.png など)"""
import argparse, json, os, sys, time, urllib.parse, urllib.request
def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--host', required=True); ap.add_argument('--port', type=int, default=8901); ap.add_argument('--list', action='store_true')
    ap.add_argument('--name', nargs='*', default=[]); ap.add_argument('--latest', action='store_true'); ap.add_argument('--all', action='store_true'); ap.add_argument('--update', action='store_true')
    ap.add_argument('--out', default='records'); a = ap.parse_args()
    tok = os.environ.get('SO101_TOKEN') or (open(os.path.expanduser('~/.so101_token')).read().strip() if os.path.exists(os.path.expanduser('~/.so101_token')) else '')
    if not tok: sys.exit('合言葉が無い(SO101_TOKEN か ~/.so101_token)')
    base = f'http://{a.host}:{a.port}'
    def get(p, raw=False):
        with urllib.request.urlopen(urllib.request.Request(base + p, headers={'X-So101-Token': tok}), timeout=30) as r: return r.read() if raw else json.load(r)
    R = get('/v1/records')['records']; now = time.time()
    if a.list or not (a.name or a.latest or a.all):
        for r in R: print(f"{r['name']}  {r['files']:6d} ファイル  {r['bytes'] / 1e6:8.1f} MB  最後の変更 {time.strftime('%m-%d %H:%M', time.localtime(r['mtime']))}{'  (書いている途中)' if now - r['mtime'] < 60 else ''}")
        return
    names = [r['name'] for r in R] if a.all else ([R[-1]['name']] if a.latest and R else []) + a.name
    busy = {r['name'] for r in R if now - r['mtime'] < 60}; names = list(dict.fromkeys(names + ['_data']))
    for n in names:
        if n in busy: print(f'{n}: 書いている途中なので飛ばす'); continue
        F = get(f'/v1/records/{urllib.parse.quote(n)}/files')['files']; d = os.path.join(a.out, '_data_計測PC' if n == '_data' else n); new = skip = diff = 0; size = 0; t0 = time.time()
        for rel, sz, mt in F:
            p = os.path.join(d, *rel.split('/'))
            if os.path.exists(p):
                if os.path.getsize(p) == sz: skip += 1; continue
                if not a.update: diff += 1; print(f'  大きさが違うので写さない: {n}/{rel}(ここ {os.path.getsize(p)}、向こう {sz})'); continue
                os.rename(p, f'{p}.old_{time.strftime("%Y%m%d_%H%M%S")}')
            os.makedirs(os.path.dirname(p), exist_ok=True); b = get(f'/v1/records/{urllib.parse.quote(n)}/file?path={urllib.parse.quote(rel)}', raw=True)
            if len(b) != sz: sys.exit(f'{n}/{rel}: 大きさが合わない({len(b)} / {sz})。止める')
            with open(p + '.part', 'wb') as f: f.write(b)
            os.replace(p + '.part', p); os.utime(p, (mt, mt)); new += 1; size += sz
        print(f'{n}: 写した {new}({size / 1e6:.1f} MB、{time.time() - t0:.0f} 秒)、もうある {skip}、大きさが違う {diff} → {d}')
if __name__ == '__main__': main()
