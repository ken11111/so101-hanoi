"""起動の前に、前の更新で置き換えられなかったファイル(<道>.new)を置き換える。tools/start.bat が、サーバーと画面を起動する前に呼ぶ。  python finish_update.py <kit のフォルダ>"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import updater
k = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
d = updater.finish_staged(k); print('置き換えた: ' + ', '.join(d) if d else '置き換えるものはありません')
