# cobbota_chess

COBOTTA でチェスを指すロボット。いまは到達性の検証だけがある。

## 到達性の検証

```bash
./run_reachability.sh
```

必要なもの: Linux、git、Python 3.12以上(venv付き)、github.com と pypi.org への接続(初回のみ)。
ROS と Gazebo は不要。確認した環境は Ubuntu 24.04 / Python 3.13 で、所要は約40秒。

公式モデルの取得、テスト、64マスの判定、配置の探索を行い、次を書き出す。

| ファイル | 内容 |
|---|---|
| `results/report.md` | 8x8の表、失敗の理由、推奨配置 |
| `results/reachability.csv` | マスと高さごとの関節角、余裕、最も近い物体 |
| `results/placement.json` | 推奨配置 |
| `results/recommended.png` | 推奨配置での姿勢 |

寸法や探索範囲は `reachability/config.yaml` で変える。

### 結果

- 初期配置(盤の外枠から100 mm): つかむ高さ 62/64、運ぶ高さ 60/64。
  手前中央のマスが近すぎて、J3が上限の140度を超える。
- 推奨配置: **外枠からJ1軸まで130 mm、ロボットと盤の底面は同じ高さ、横ずれ0**。128/128 成功。

### 前提

- 盤は 207x202x20 mm、1マス22 mm。207 mm の辺がロボットから遠ざかる向きと仮定した。
  逆でも手前端の差は2.5 mmで、見込んだ設置誤差±10 mmに収まる。
- ランク1がロボット側。ロボットが黒側に座るなら a1 を h8 と読み替える。
- つかむ高さは指先が盤上15 mm。運ぶ高さは、持ったキングの底が他のキングの頭頂から10 mm上(指先は盤上74 mm)。どちらも仮定。
- `assets/chess_sim_models/` がリポジトリにないため、全駒を高さ49 mm・直径17 mmの円柱とみなした。
- 配置は、指先5〜115 mmの全高さと設置誤差±10 mmで届くことを求め、関節余裕の最小値が最大のものを選ぶ。

### 判定の方法

- 真下向きの姿勢では、可動範囲内の解は J1の前後 x 肘の上下 の4候補しかない。
  全候補を式で解くので、「届かない」は解の見落としではない。URDFの順運動学と、別の反復解法で照合している。
- 自己干渉は、機構として隣り合う組を除く34組を公式メッシュで調べる。公式SRDFが省く組も含む。
- 盤、設置面、底上げ台、駒の層(高さ49 mm)と腕の干渉も調べる。
- 隣の駒とグリッパの干渉は合否に含めず、レポートの4章に分けた。
- 2点の間は真上への持ち上げだけを確認した。マス間の移動の軌道は未検証。

### COBOTTAのモデル

どちらもデンソーウェーブ公式。`run_reachability.sh` がコミットを固定して `third_party/` に取得し、このリポジトリには同梱しない。

| | [denso_robot_ros2](https://github.com/DENSORobot/denso_robot_ros2) | [denso_cobotta_ros](https://github.com/DENSORobot/denso_cobotta_ros) |
|---|---|---|
| 使った部分 | アームのURDF・メッシュ | 電動グリッパのURDF・メッシュ |
| 対応 | ROS 2 Humble、MoveIt 2 | ROS 1(Kinetic / Melodic) |
| ライセンス | URDFとMoveIt設定のパッケージは Apache 2.0 | GPL v2 |
| 注意 | グリッパが含まれない | ROS 2では動かない |
