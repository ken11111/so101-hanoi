#!/bin/bash
# 別の PC へ写せるフォルダ dist/so101_kit を作る。 tools/make_kit.sh   (ダウンロードは .cache/ に残す)
set -euo pipefail
cd "$(dirname "$0")/.."; R=$PWD; C=$R/.cache; K=$R/dist/so101_kit; PYV=3.12.10; UV=$(command -v uv || echo ~/.local/bin/uv)
mkdir -p "$C" dist
(cd gui && cargo build --release --target x86_64-pc-windows-gnu)
[ -f "$C/py.zip" ] || { curl -fsSL -o "$C/py.zip.part" "https://www.python.org/ftp/python/$PYV/python-$PYV-embed-amd64.zip"; mv "$C/py.zip.part" "$C/py.zip"; }
[ ! -f tools/py.sha256 ] && sha256sum "$C/py.zip" | cut -d' ' -f1 > tools/py.sha256
[ "$(sha256sum "$C/py.zip" | cut -d' ' -f1)" = "$(cat tools/py.sha256)" ] || { echo "Python の zip が前と違う"; exit 1; }
rm -rf "$C/kit"; mkdir -p "$C/kit/app/python/lib" "$C/kit/models" "$C/kit/config/arms" "$C/kit/data"; N=$C/kit
python3 -m zipfile -e "$C/py.zip" "$N/app/python"
printf 'python312.zip\n.\nlib\nimport site\n' > "$N/app/python/python312._pth"
"$UV" pip install -q --no-deps --target "$N/app/python/lib" --python-platform x86_64-pc-windows-msvc --python-version 3.12 --only-binary :all: -r tools/requirements.txt
cp "$N"/app/python/lib/Scripts/{msvcp140,msvcp140_1,vcruntime140,vcruntime140_1}.dll "$N/app/python/"; rm -rf "$N/app/python/lib/Scripts" "$N/app/python/lib/.lock"   # 入れていない PC でも動くように、実行に要る DLL を python.exe の隣に置く
cp gui/target/x86_64-pc-windows-gnu/release/so101_gui.exe "$N/app/"; cp gui/LICENSE_SO-ARM100 "$N/app/"   # 3D の形の元(SO-ARM100、Apache 2.0)
mkdir "$N/app/server" "$N/app/detector"; cp server/{server,model,infer,safety,units,mock_arm,arm_sts,fake_sts,homing,compare,lift,pose,updater,finish_update,cam_check,restart,cam_geo}.py server/kin.json server/dyn.json server/stand_check.py tools/check.py "$N/app/server/"
echo "カメラでの検出のプログラムを、後でここに入れる(docs/設計.md 3.6)" > "$N/app/detector/README.txt"
cp -r models/* "$N/models/"; cp config/common.toml "$N/config/"; cp tools/start.bat tools/stand_ref.bat tools/stand_check.bat README_KIT.md "$N/"; mv "$N/README_KIT.md" "$N/README.md"
find "$N" -name __pycache__ -prune -exec rm -rf {} +
python3 - "$N" <<'P'
import sys,os,json,hashlib,time
k=sys.argv[1]; F={}
for d,_,fs in os.walk(k):
    for f in fs:
        p=os.path.join(d,f); r=os.path.relpath(p,k).replace(os.sep,'/')
        if r.startswith('config/'): continue
        F[r]=hashlib.sha256(open(p,'rb').read()).hexdigest()
json.dump(dict(version='0.1.0',built=time.strftime('%Y-%m-%d %H:%M'),files=F),open(k+'/VERSION.json','w'),indent=0)
P
mkdir -p "$K"; rsync -a --delete --exclude /data/ --exclude /config/local.toml --exclude /config/arms/ "$N/" "$K/"; mkdir -p "$K/data" "$K/config/arms"
du -sh "$K"; echo "できた: $K"
