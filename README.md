# cobbota_chess

COBOTTA でチェスを指すロボット。いまあるのは、到達性の検証、Gazebo上で1手を指すシミュレーション、
ブラウザで対局できる体験ページ。
最終目標は実機。

## 到達性の検証

```bash
./run_reachability.sh
```

必要なもの: Linux、git、Python 3.12以上(venv付き)、github.com と pypi.org への接続(初回のみ)。
この検証に ROS と Gazebo は不要。確認した環境は Ubuntu 24.04 / Python 3.13 で、所要は約40秒。

公式モデルの取得、テスト、64マスの判定、配置の探索を行い、次を書き出す。

| ファイル | 内容 |
|---|---|
| `results/report.md` | 8x8の表、失敗の理由、推奨配置 |
| `results/gripping.md` | 駒が並んだ盤でグリッパが下りられる高さと、自作する指の太さの上限 |
| `results/reachability.csv` | マスと高さごとの関節角、余裕、最も近い物体 |
| `results/placement.json` | 推奨配置 |
| `results/recommended.png` | 推奨配置での姿勢 |

寸法や探索範囲は `reachability/config.yaml` で変える。

### 結果

- 初期配置(盤の外枠から100 mm): つかむ高さ、運ぶ高さとも 60/64。
  手前中央の c1〜f1 が近すぎて、J3が上限の140度を超える。
- 推奨配置: **外枠からJ1軸まで135 mm、ロボットと盤の底面は同じ高さ、横ずれ0**。128/128 成功。
- 駒が並んだ盤では、純正グリッパの指が短く、初期配置でもつかめないポーンがある。長い指ならどの混み方でもつかめる。詳細は `results/gripping.md`。

### 前提

- 盤と駒は `assets/chess_sim_models/`。盤の奥行き(ランク1→8)が202 mm、幅(a→h)が207 mm。
- ランク1がロボット側。ロボットが黒側に座るなら a1 を h8 と読み替える。
- つかむ高さは指先が盤上15 mm。運ぶ高さは、持ったキングの底が他のキングの頭頂から10 mm上(指先は盤上74 mm)。どちらも仮定。
- 腕の判定では、全駒を高さ49 mm・直径17 mmの円柱とみなす(安全側)。グリッパと隣の駒の判定では、STLの実形状を使う。キング以外の駒の寸法は推定値。
- 配置は、指先5〜115 mmの全高さと設置誤差±10 mmで届くことを求め、関節余裕の最小値が最大のものを選ぶ。

### 判定の方法

- 真下向きの姿勢では、可動範囲内の解は J1の前後 x 肘の上下 の4候補しかない。
  全候補を式で解くので、「届かない」は解の見落としではない。URDFの順運動学と、別の反復解法で照合している。
- 自己干渉は、機構として隣り合う組を除く34組を公式メッシュで調べる。公式SRDFが省く組も含む。
- 盤、設置面、底上げ台、駒の層(高さ49 mm)と腕の干渉も調べる。
- 隣の駒とグリッパの干渉は合否に含めず、`results/gripping.md` に分けた。
- 2点の間は真上への持ち上げだけを確認した。マス間の移動の軌道は未検証。

### COBOTTAのモデル

どちらもデンソーウェーブ公式。`run_reachability.sh` がコミットを固定して `third_party/` に取得し、このリポジトリには同梱しない。

| | [denso_robot_ros2](https://github.com/DENSORobot/denso_robot_ros2) | [denso_cobotta_ros](https://github.com/DENSORobot/denso_cobotta_ros) |
|---|---|---|
| 使った部分 | アームのURDF・メッシュ | 電動グリッパのURDF・メッシュ |
| 対応 | ROS 2 Humble、MoveIt 2 | ROS 1(Kinetic / Melodic) |
| ライセンス | URDFとMoveIt設定のパッケージは Apache 2.0 | GPL v2 |
| 注意 | グリッパが含まれない | ROS 2では動かない |

## シミュレーション

```bash
./run_simulation.sh            # 画面なし。約1分
./run_simulation.sh gui:=true  # Gazeboの画面を出す(画面のあるPC用。未確認)
```

長い指を付けて白の e2 のポーンを e4 へ動かし、駒が目的のマスに立ったか、他の駒に触れなかったかを判定する。
失敗すれば終了コードが0以外になる。動かす手は `simulation/move.yaml` で変える。

![e2からe4](results/simulation.gif)

- ROS 2 Jazzy + Gazebo Harmonic、Ubuntu 24.04。Jazzyが未導入なら、初回に `.ros_env/` へ自動で入れる(約6 GB)。
  aptで入れたJazzyも使う作りだが、未確認。
- 画面のないサーバーでは、描画のために `apt install libegl-mesa0 libgl1-mesa-dri libegl1` が必要。
- 流れ: `prepare.py` が軌道を計画し、`demo.py` が標準の `FollowJointTrajectory` でコントローラに送る。
  実機では `ros2_control` のハードウェア部分(`GazeboSimSystem`)を差し替える。
- 軌道は自前の逆運動学で作る。MoveIt 2 は環境に入れてあるだけで、まだ使っていない。

### 実機と違うところ

- 駒の位置は既知としている。カメラでの認識はない。
- 腕の質量は公式ROS 1版の概算値。グリッパの質量、腕の最大トルク、摩擦は仮の値。
- 左右の指の連動はGazeboの物理エンジンが拘束として扱えず、制御側の追従で代用している。運搬中に駒が最大約1 mm横へずれるのはこの影響とみられる。
- 腕は位置指令にほぼ完全に追従する。実機の誤差や遅れは再現していない。
- 対応するのは初期配置から空きマスへの1手だけ。駒を取る手と、続けて指すことは未対応。
- 指は自作の長い指(`assets/long_finger/`、単位mmのSTL)。`simulation/move.yaml` の `finger: official` で純正に戻せる。純正では d2 と e2 のポーンを動かせない。
- 長い指の、グリッパへの取付け部は未設計。樹脂(PLA)では20 Nで約2 mmたわむ概算なので、実機では金属か、把持力の制限を検討する。

## 体験ページ

`docs/` は、ブラウザの中だけで動く対局ページ。白を動かすと、ロボットが黒の駒をつかんで指し返す。
サーバーは静的ファイルを配るだけなので、GitHub Pages でも公開できる(Settings → Pages で `/docs` を選ぶ)。

```bash
python3 -m http.server 8000 -d docs     # http://localhost:8000 を開く
node tools/test_web.mjs 1 7 60          # 画面なしの対局で、つかみ損ねとずれを調べる(Node.js 22.7以上)
node tools/test_page.cjs                # ブラウザ操作の確認(Playwrightが必要)
.venv/bin/python tools/build_web.py     # モデルを作り直す(run_reachability.sh の後)
```

- 物理は MuJoCo。Gazebo版とは別の計算で、`docs/sim.js` に動作の手順、`docs/robot.js` に逆運動学と軌道がある。
- 本物の接触計算で動かすのはロボットの手だけ。人の駒とポーンの昇格は、位置を直接動かす。
- 駒の位置は、仮想の上カメラの画像から求める(`docs/vision.js`)。人の駒はマスの中心から最大2 mmずらして置く。
  盤の四隅の緑の印でカメラの姿勢を求め、駒の形から計算した輪郭を画像の境目に合わせる。機械学習は使わない。
  位置の誤差は最大約0.5 mm。わざとずらした試験では、2 mmまではすべてつかめた。
- どのマスに何があるかは指し手から判断し、画像からは読み取らない。横カメラとレンズのゆがみは未実装。
- 質量、摩擦、把持力は仮の値。
- 腕と駒の衝突は計算しない。グリッパ本体と指は計算する。
- 接触は計算の都合で少し柔らかく、指が駒に約0.2 mmめり込む。`tools/test_web.mjs` は0.3 mmを超えると失敗にする。
- チェスAIは自作の簡単な探索(`docs/ai.js`)。
- グリッパ本体は簡略形。公式の形状データはGPLなので含めていない。
