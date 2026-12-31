# ソフトウェアの設計

2026-12-21 の最終発表の時点で、実際に動いているソフトの作りです。動かし方は [real_robot.md](real_robot.md)、各ファイルの役割は [files.md](files.md) を見てください。

最初の計画（ノードを 4 つに分け、サービスとアクションでつなぐ案）からは変わっています。違いは最後の「[最初の計画から変えたこと](#最初の計画から変えたこと)」にまとめました。

## 決まりごと

- 動作とソルバーは **C++17**、認識・校正・デモの画面は **Python**。どちらも `tukamukai` パッケージに入っている
- カメラ（RealSense D435 / D435i / D415）は **ハンドに付ける**
- 単位は **メートルとラジアン**（引数の名前に `_deg` が付くものは度）。基準はロボットの土台（`base_link`）で、+x が前、+y が左
- 1 マスは 20 mm

## 全体の構成

```mermaid
flowchart LR
    cam["RealSense<br>realsense2_camera"]
    rec["認識<br>piece_tf_node.py"]
    main["司令塔と動作<br>pick_place_node<br>（ソルバーを含む）"]
    arm["CRANE-X7<br>MoveIt"]
    view["デモの画面<br>demo_view.py"]
    cam -- "カラー画像・camera_info" --> rec
    rec -- "tf：ピースとケースの位置・向き" --> main
    main -- "動きの指令" --> arm
    arm -- "tf：カメラの位置" --> rec
    rec -- "ピースを描いた画像" --> view
    main -- "解と進み具合" --> view
```

| ノード | 役割 |
|---|---|
| `realsense2_camera` | カラー画像を出す |
| `piece_tf_node.py` | 画像からピースとケースを見つけ、位置と向きを tf で出す |
| `pick_place_node` | 解く、見に行く、つかむ、置く、を順に進める。アームは MoveIt（MoveGroupInterface）で動かす |
| `demo_view.py` | 認識した画像、解の盤面、今何個目かを 1 枚の画面にする |
| `camera_calib.py` | カメラの取り付け位置を校正する（デモでは使わない） |
| `solver_viz` | 解を RViz に出す（ロボットなしで試す用） |

ロボット側（`crane_x7_examples` の `demo.launch.py`）は先に別で起動します。`main.launch.py` は、カメラ・認識・デモの画面・動作をまとめて起動します。

## ノード間のやりとり

独自のメッセージ型は作らず、標準の型と tf だけを使っています。

| 名前 | 型 | 送る → 受ける | 中身 |
|---|---|---|---|
| `/camera/color/image_raw` | `sensor_msgs/Image` | カメラ → 認識 | カラー画像 |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | カメラ → 認識 | カメラの内部パラメータ |
| tf `piece_<種類>_<番号>` | tf | 認識 → 動作 | ピースの取っ手の位置と、ピースの向き |
| tf `tukamukai_case` | tf | 認識 → 動作 | ケースのマス (0, 0) の外側の角と、ケースの向き |
| `/piece_tf_node/board` | `std_msgs/String`（JSON） | 認識 → 動作 | 見分けた盤の大きさ（`board:=auto` のとき） |
| `/piece_tf_node/case` | `std_msgs/String`（JSON） | 認識 → 校正 | ケースを測った値 |
| `/piece_tf_node/image` | `sensor_msgs/Image` | 認識 → デモの画面 | 見つけたピースとケースを描いた画像 |
| `/tukamukai/plan` | `std_msgs/String`（JSON） | 動作 → デモの画面 | 解、今何個目か、止まった理由 |
| `/tukamukai/seen` | `std_msgs/String`（JSON） | 動作 → デモの画面 | 覚えているピースの地図 |

## 動く順番（8×8 のデモ）

1. **解く**：決めておいたピースの個数（カメラで数えた個数ではない）でソルバーが配置を求め、置く順番を決める。解けなければ、アームを動かす前に止まる。`board:=auto` のときは盤の大きさを見分けたあと、`player_prefill:=true` のときは人が置いたピースを読んだあとに解く
2. **ケースを見る**：ケースの上でケースの位置と向きを測る。ピースを置くと黒い円が隠れるので、空のうちに 1 回だけ見る（`case_source:=fixed` なら、引数の `case_x`・`case_y` を使い、見ない）
3. **一巡する**：左から右へ 6 か所の撮影姿勢を回り、見えたピースを全部覚える
4. **1 個ずつ置く**：次の動きを、置き終わるまでくり返す
   1. 覚えているピースから、置きたい種類で、手首が届くものを選ぶ
   2. ピースの真上で撮り直し、位置と向きを直す
   3. 下ろしてつかみ、持ち上げる
   4. ケースの上へ運び、手首を回して向きを合わせる
   5. ケースの少し上で離し、上に逃げる

手首が届くピースがないときは、同じ種類の置き先を入れ替える、撮影姿勢をもう一度見る、ピースをその場で持ち替える、の順に試します。動作に失敗したら、その場で止まって理由をデモの画面とログに出します。

## 認識

| 項目 | やり方 | ファイル |
|---|---|---|
| ピースの種類 | 色（HSV）で切り出し、形で 7 種類を見分ける。色の近いもの（赤・オレンジ・黄、水色・青）はまとめて切り出す | `src/piece_detect.py` |
| ピースの向き | ピースの形を回して画像の領域と重ね、一番よく重なる角度にする | `src/piece_detect.py`、[piece_angle.md](piece_angle.md) |
| ピースの位置 | 色の領域の重心を通るカメラの視線と、ピースの上面の高さの平面が交わる点。**深度画像は使わない** | `src/piece_tf_node.py` |
| ケースの位置と向き | ケースの黒い円の並びと、枠の黒い 2 辺から求める。ArUco マーカーは使わない | `src/case_dots.py`、`src/case_rim.py` |

- 画像の位置は、tf2 でカメラの座標からロボットの座標に直す。カメラの取り付け位置（`mount_x`・`mount_y`・`mount_z`）が合っていないと、その分ずれる。カメラを付け直したら、毎回確かめる（[real_robot_tips.md](real_robot_tips.md)）
- アームが動いている間は tf を出さない
- ピースが画像の端で切れると、重心がずれて位置もずれる

## ソルバーと置く順番

ROS に依存しないライブラリで、ロボットなしで試せます（`ros2 run tukamukai solver_demo`）。

| 処理 | やり方 | ファイル |
|---|---|---|
| 配置を求める | 盤面を 64 ビットで表し、入れ方が最も少ないマスから埋めるバックトラッキング。裏返しは使わない | `src/solver.cpp` |
| 置く順番 | 角から詰め、両側をふさがれたすき間に入れる回数が少ない順にする | `src/place_order.cpp` |
| 座標の変換 | 解のマスと回転角を、ケース座標からロボット座標の位置と向きに直す | `src/board_geometry.cpp` |

## 動作

- 手は真下に向け、ピースの上の**取っ手**をつかむ。つかみ方は全種類で同じ
- つかむ前と置く前に、手の位置と傾きを測って目標とのずれを直す
- ピースは、ケースに押し込まずに少し上で離す（`fill_release_dz`）
- 腕の届く範囲や手首の角度の制限があるので、ピースは土台から 19〜30 cm に置く
- 計算は `include/tukamukai/planar_ik.hpp`（平らな形の腕の角度）、`src/grasp_yaw.cpp`（届く手の向き）、`src/piece_assignment.cpp`（どのピースをつかむか）に分けてある

`pick_place_node` は、`mode:=` で試験用の動き（`mount_check`、`pick_move` など）もできます（→ [real_robot.md](real_robot.md)）。

## ロボットなしで確かめる

| 確かめること | 方法 |
|---|---|
| 計算と認識の処理 | `colcon test --packages-select tukamukai`（PR のたびに GitHub Actions でも実行） |
| 解と置く順番 | `ros2 launch tukamukai solver_viz.launch.py preset:=8x8` |
| 腕の動き | `demo.launch.py use_mock_components:=true`（Mock）か Gazebo。どちらもカメラの画像は出ない |

## 最初の計画から変えたこと

| 項目 | 最初の計画（2026-10） | 今 |
|---|---|---|
| ノードの分け方 | 認識 2 つ・司令塔・動作の 4 つ | 認識 1 つと、司令塔と動作をまとめた 1 つ |
| やりとり | 独自の型のサービスとアクション | tf と、標準の型のトピック |
| 言語 | すべて C++ | 認識・校正・画面は Python |
| ケースの位置 | ArUco マーカー | 黒い円の模様と、枠の黒い 2 辺 |
| ピースの位置 | 深度画像 | 画像の位置と、ピースの高さからの計算 |
| 撮るタイミング | 1 個置くたびに全体を撮り直す | 最初の一巡で覚え、つかむ前に真上で撮り直す |

## 残っている課題

実機の結果と残っている課題は、[tests/README.md](tests/README.md) にあります。
