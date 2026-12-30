# SO-101 で「ハノイの塔」を解く

シミュレーションで学習した AI(ACT)が、ロボットアーム SO-101 で、3 つのコマの穴を棒に通しながら 7 手で移す。
**当たりやずれに気づいて動きを変え、だめなら止まる** 仕組みを、AI の外側に足した。

- 毎回同じずれ(モーターの原点・手先の高さ・手ごとの片寄り)→ 前もって直す
- 棒への当たり → 肩のトルクで気づいて入れ直し、強く押したら安全のため止まる
- つかみ損ね → 指の開きで気づいて、運ばずに止まる
- 毎回変わるずれ → 右の棒では、棒の上で一度止まり、カメラで測って、当たる前に直す

**結果(2026-12-20 まで)**: 棒を立てて 151 回試行し、27 回成功。対策を仕上げた後は 5 回中 4 回(4 回連続)。
別の日の試行は、調整後は 6 回中 4 回成功(レポートの 4.4)。`robot/` は、2026-12-20 に 4 回続けて成功したときの版である。くわしくは [report/report.pdf](report/report.pdf)。

## 中身

| フォルダ | 中身 |
|---|---|
| [report/](report/) | レポート(`report.pdf`)と、経過・数字の出どころを書いた詳細版(`report_detail.pdf`) |
| [hardware/](hardware/) | コマ・台座・当て板の印刷データ、部品表、置き方 |
| [simulation/](simulation/) | Gazebo の環境。お手本 → 変換 → 学習 → 評価、設定の探索(CEM)、強化学習(PPO) |
| [docs/diagrams/](docs/diagrams/) | システム構成の図と、その元 |
| [robot/](robot/) | 実機の PC に入れたソフト。制御(Python)、操作画面(Rust)、設定 |
| [data/](data/) | 実機の試行の表と記録 |
| [analysis/](analysis/) | レポートの数字を出した集計 |
| [LICENSES/](LICENSES/) | 使った物のライセンス |

学習済みのモデル(`model.onnx`、191 MB)は大きいので、[Release](https://github.com/ken11111/so101-hanoi/releases/tag/v1.0) に置いた。ダウンロードして、`robot/models/g3g/` に入れて使う。

## 動かす前に(実機)

**腕は、強く・速く動く。** 電源を手元で切れるようにし、腕を机に固定し、動く範囲に手や顔を入れない。
止める仕組みは、作者の 1 台の腕で確かめた物で、安全を保証する物ではない。
設定の値(`robot/config/local.example.toml`)は、作者の腕・台座・カメラの置き方で測った物なので、自分の環境で測り直す。

## システム構成

![システム構成](docs/diagrams/system.png)

- 腕への指令は、制御サーバーだけが出す。動かしている間に操作画面の応答が 1 秒途切れたら、制御サーバーが止める
- カメラの画像は、操作画面がファイルに書き、制御サーバーが最新の 1 枚を読んで、ずれを測る

制御サーバーの中の図は [robot/README.md](robot/README.md) にある。

図の元は [docs/diagrams/](docs/diagrams/) の `.puml`([C4-PlantUML](https://github.com/plantuml-stdlib/C4-PlantUML))。直したら、PlantUML で PNG を作り直す。

```
plantuml -tpng -Sdpi=144 docs/diagrams/*.puml      # 日本語の字体(Noto Sans CJK JP)が要る
```

コードの説明にある「T105」などは、作業の順に付けた番号である。`docs/…` や `PLAN.md` は作業の記録を指し、このリポジトリには入れていない。

## ライセンス

このリポジトリの物は Apache License 2.0([LICENSE](LICENSE)、[NOTICE](NOTICE))。腕の形など、元のある物は [LICENSES/](LICENSES/) に書いた。
