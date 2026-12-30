# 印刷する物と部品

| 物 | ファイル | 数 |
|---|---|---|
| コマ 小(黄、外径 30 mm) | `pieces/ring_so101_g28_od30.stl` | 1 |
| コマ 中(青、外径 37 mm) | `pieces/ring_so101_g28_od37.stl` | 1 |
| コマ 大(赤、外径 45 mm) | `pieces/ring_so101_g28_od45.stl` | 1 |
| 台座(直径 80 mm、厚さ 15 mm、穴 8.2 mm・深さ 14 mm) | `stands/rod_base_flat_d8.2.stl` | 3 |
| 当て板(台座を決まった所へ置くガイド) | `guide/out/*.stl`。数と組み方は [guide/README.md](guide/README.md) | 一式 |
| 棒(直径 8 mm のアルミの丸棒、長さ 139 mm) | 台座の穴に 14 mm 差す(上に 125 mm 出る) | 3 |

## コマの寸法

- 高さ 46 mm、穴の直径 22 mm。棒とのすき間は片側 7 mm
- 外側に、指が入る溝がある。幅 28 mm、深さは小が 1 mm、中・大が 2 mm。底から 9〜37 mm の所
- 溝が無いと、シミュレーションでは運ぶ間に小のコマが最大 19 mm ずり落ちた。溝の幅が 22 mm では、開いた指が縁にはさまった
- `pieces/ring_so101_g28.scad` の外径を変えると、別の大きさを作れる(`make_ring_g28_stl.py` は OpenSCAD なしで STL を書き出す)

## 置き方

- 台座の中心を、腕の土台の回る軸から 280 mm、−60°・0°・+60° に置く
- 台座は当て板の輪に入れて置くだけで、机には固定しない

## 使った腕とカメラ

- 腕: SO-101(SO-ARM101)。[TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)
- カメラ: 上から写す Web カメラ 1 台(c922 Pro Stream Webcam、1280×720)
