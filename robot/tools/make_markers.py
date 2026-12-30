"""机に貼るマーカの、印刷用の PDF(A4、原寸)と、置き場所の図を作る。 python tools/make_markers.py   仕様は docs/マーカの仕様.md"""
import os, sys
R = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(R, 'detector'))
import cv2, numpy as np, geom as G
from PIL import Image, ImageDraw, ImageFont
F = os.environ.get('FONT') or next(p for p in ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc', os.path.expanduser('~/.fonts/NotoSansJP-Regular.ttf'), '/mnt/c/Windows/Fonts/YuGothM.ttc', '/mnt/c/Windows/Fonts/meiryo.ttc') if os.path.exists(p))
mm = lambda v: int(round(v * 300 / 25.4)); ft = lambda n: ImageFont.truetype(F, n); D = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50); WHERE = {0: '腕から見て右・手前', 1: '腕から見て左・手前', 2: '腕から見て右・奥', 3: '腕から見て左・奥'}
def sheet():
    im = Image.new('L', (mm(210), mm(297)), 255); d = ImageDraw.Draw(im); c = mm(10); d.text((mm(105), mm(11)), '机に貼るマーカ(ArUco 4×4_50、番号 0〜3、黒い四角 60 mm)', 0, ft(44), 'mm'); d.text((mm(105), mm(18)), '倍率 100 %(「実際のサイズ」)で印刷。下の線が 100 mm か、定規で確かめる', 0, ft(38), 'mm')
    for i in range(4):
        x, y = mm(12 + (i % 2) * 102), mm(32 + (i // 2) * 112); w = mm(84); d.rectangle([x, y, x + w, y + w], outline=170, width=2); t = cv2.aruco.generateImageMarker(D, i, 6 * c); im.paste(Image.fromarray(t), (x + (w - 6 * c) // 2, y + (w - 6 * c) // 2)); d.text((x + w // 2, y + mm(2.5)), f'↑ 上(腕から遠い側) 番号 {i}', 0, ft(30), 'mm'); d.text((x + w // 2, y + w + mm(5)), f'番号 {i}: {WHERE[i]}', 0, ft(44), 'mm')
    d.text((mm(105), mm(246)), '灰色の線で切る(84 mm 角。まわりの白も要る)', 0, ft(38), 'mm'); x0, y0 = mm(55), mm(264); d.line([x0, y0, x0 + mm(100), y0], 0, 4)
    for k in range(11): d.line([x0 + mm(k * 10), y0 - mm(3 if k % 5 else 5), x0 + mm(k * 10), y0], 0, 4)
    d.text((mm(105), mm(271)), 'この線が 100 mm', 0, ft(40), 'mm'); return im
def layout():
    im = Image.new('RGB', (1150, 820), 'white'); d = ImageDraw.Draw(im); s = 1.15; O = (575, 690); P = lambda x, y: (O[0] - y * s, O[1] - x * s); dim = lambda a, b, t, off=(0, 0), an='mm': (d.line([P(*a), P(*b)], '#1565c0', 2), d.text(tuple(sum(v) / 2 + o for v, o in zip(zip(P(*a), P(*b)), off)), t, '#1565c0', ft(19), an))
    d.text((575, 28), 'マーカの置き場所(上から見た図。長さは mm)', 'black', ft(26), 'mm'); d.line([P(-40, 0), P(470, 0)], '#999', 1); d.line([P(0, -400), P(0, 400)], '#999', 1); d.text(P(490, 0), '前(腕の正面、0°)', '#555', ft(20), 'mm')
    d.rounded_rectangle([*P(45, 45), *P(-75, -45)], 8, fill='#ddd', outline='#888'); d.ellipse([O[0] - 7, O[1] - 7, O[0] + 7, O[1] + 7], fill='#c62828'); d.text((O[0], O[1] + 50), '赤い点 = 土台の回転軸(ここが 0)', '#c62828', ft(20), 'mm')
    for a, (x, y) in G.RODS.items(): q = P((x - G.PAN_X) * 1e3, y * 1e3); d.ellipse([q[0] - 46, q[1] - 46, q[0] + 46, q[1] + 46], fill='#eee', outline='#888'); d.ellipse([q[0] - 5, q[1] - 5, q[0] + 5, q[1] + 5], fill='black'); d.text((q[0], q[1] + 26), f'棒 {a}°', 'black', ft(18), 'mm')
    M = {i: ((x - G.PAN_X) * 1e3, y * 1e3) for i, (x, y) in G.TAG_C.items()}; B = {a: ((x - G.PAN_X) * 1e3, y * 1e3) for a, (x, y) in G.RODS.items()}
    dim(M[0], M[1], '660', (150, 14)); dim(M[2], M[3], '400', (110, -14)); dim(M[0], M[2], '392', (34, 0)); dim(M[1], M[3], '392', (-34, 0)); dim(B[60], M[1], '156', (24, 18)); dim(B[-60], M[0], '156', (-24, 18)); dim(B[0], M[2], '224', (0, 24)); dim(B[0], M[3], '224', (0, 24))
    for i, (x, y) in M.items():
        q = P(x, y); t = Image.fromarray(cv2.aruco.generateImageMarker(D, i, 66)).convert('RGB'); d.rectangle([q[0] - 48, q[1] - 48, q[0] + 48, q[1] + 48], fill='white', outline='#888'); im.paste(t, (int(q[0] - 33), int(q[1] - 33))); d.text((q[0], q[1] + 62), f'番号 {i}(前 {x:.0f}、{"左" if y > 0 else "右"} {abs(y):.0f})', 'black', ft(18), 'mm')
    return im
if __name__ == '__main__':
    Image.init()
    s = sheet(); p = os.path.join(R, 'docs', '印刷用', 'マーカ_60mm_A4.pdf'); s.save(p, resolution=300.0); q = os.path.join(R, 'docs', '図', '図18_マーカの置き場所.png'); layout().save(q)
    c, i, _ = cv2.aruco.ArucoDetector(D).detectMarkers(np.array(s)); print('読めた番号と一辺[mm]', sorted((int(k), round(float(np.linalg.norm(x[0][0] - x[0][1])) * 25.4 / 300, 2), '上が上' if x[0][0][1] < x[0][3][1] and x[0][0][0] < x[0][1][0] else '逆') for x, k in zip(c, i.ravel())))
