# チェス盤・駒モデル(シミュレーション用)

- meshes/ : STL(単位 mm)。URDF/SDF 側で 0.001 倍して m に変換済み
- urdf/ : 盤と駒12種。RViz / PyBullet / MuJoCo など
- gazebo_models/ と chess_world.sdf : Gazebo 用。初期配置済み
- initial_position.json : 32駒の初期位置(m)

## Gazebo での起動
新しい Gazebo (gz sim):

    export GZ_SIM_RESOURCE_PATH=$PWD/gazebo_models:$GZ_SIM_RESOURCE_PATH
    gz sim chess_world.sdf

Gazebo Classic:

    export GAZEBO_MODEL_PATH=$PWD/gazebo_models:$GAZEBO_MODEL_PATH
    gazebo chess_world.sdf

## 座標
原点は盤の底面中央。x は a→h、y は 1→8、盤の上面は z = 0.020 m。
マスの中心: x = (列-3.5)*0.022, y = (段-3.5)*0.022 (列・段とも 0〜7、a1 = 0,0)

## 寸法
盤 207x202x20 mm、マス 22 mm、キング 高さ49 / 底17 mm は商品の公称値。
それ以外の駒の寸法、形、質量(木材 700 kg/m3 で計算)、摩擦は推定値。磁石は未実装。

| 駒 | 高さ mm | 底の直径 mm |
|---|---|---|
| king | 49 | 17 |
| queen | 44 | 16 |
| bishop | 36 | 14.5 |
| knight | 31 | 14.5 |
| rook | 28.5 | 14.5 |
| pawn | 26 | 13 |
