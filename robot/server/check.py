"""VERSION.json と実際のファイルを比べる。 app\\python\\python.exe app\\server\\check.py"""
import hashlib, json, os, sys
K = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')); bad = []
for p, h in json.load(open(os.path.join(K, 'VERSION.json'), encoding='utf-8'))['files'].items():
    f = os.path.join(K, p)
    if not os.path.exists(f): bad.append('無い ' + p)
    elif hashlib.sha256(open(f, 'rb').read()).hexdigest() != h: bad.append('違う ' + p)
sys.stdout.reconfigure(encoding='utf-8', errors='replace'); print('\n'.join(bad) or 'すべて一致'); sys.exit(bool(bad))
