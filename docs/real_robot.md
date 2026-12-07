# 実機（CRANE-X7）の動かし方

CRANE-X7 本体を PC につないで動かす手順です。2026-10-19 にこの手順で、カメラなしのサンプル5つ（`gripper_control`・`pose_groupstate`・`joint_values`・`cartesian_path`・`pick_and_place`）が実機で動くことを確かめました。

RViz の操作やサンプルの中身はシミュレーションと同じです（→ [simulation.md](simulation.md)）。シミュレーションとの違いは、**USB の設定が毎回いる**ことと、**サンプルに `use_sim_time:=true` を付けない**ことです。

## 0. 始める前に（最初の1回だけ）

- [README のセットアップ](../README.md#セットアップ) が終わっていること（ビルドまで）
- README の手順3（`sudo usermod -aG dialout $USER`）を実行して、ログインし直していること。次のコマンドで `dialout` が表示されれば OK です

```bash
groups
```

- `crane_x7_ros` に、腕の I ゲインのパッチを当てていること（下の「腕の I ゲインのパッチ」）

### 腕の I ゲインのパッチ

rt-net の `crane_x7_ros`（`crane_x7_control/src/crane_x7_hardware.cpp`）は、腕のモーターを P = 800・I = 0 で動かします。I = 0 だと、腕の重さで目標より 10〜13 mm 下で止まります（2026-11-09 の実機の記録 `docs/tests/2026-11-09_camera_pick.md`。PR #81 で入る）。そこで、腕にだけ I = 100 を入れます。ハンドは、握ったまま積分がたまって熱くなるので I = 0 のままです。

**本パッケージのつかむ高さ（`pick_z` など）は、このパッチを当てた前提の値です。** 当てていない PC では指先が下がり、ピースの本体をつかんだり机に当たったりします。

パッチは [patches/crane_x7_ros_i_gain.patch](patches/crane_x7_ros_i_gain.patch)。`crane_x7_ros` の `jazzy` ブランチ f30e8ff（2026-10-01）に対して作りました。

```bash
cd ~/ros2_ws/src/crane_x7_ros
git apply --check ~/ros2_ws/src/seisakuron2026_tukamukai/docs/patches/crane_x7_ros_i_gain.patch  # 当てられるか確かめる
git apply ~/ros2_ws/src/seisakuron2026_tukamukai/docs/patches/crane_x7_ros_i_gain.patch
cd ~/ros2_ws
colcon build --symlink-install --packages-select crane_x7_control
```

- 当たったかは、実機を起動したときのログに `Position PID gains: arm P=800 I=100 D=0, hand I=0` と出るかで確かめます
- 外すときは `git apply -R`（同じパッチ）
- `crane_x7_ros` を `git pull` で更新して `git apply --check` が失敗したら、`crane_x7_hardware.cpp` の `START_I_GAIN` まわりを手で直します

## 1. ロボットをつなぐ

1. まわりに人や物がないことを確かめる
2. CRANE-X7 の電源を入れ、USB ケーブルで PC につなぐ
3. PC がロボットを認識したか確かめる

```bash
ls -l /dev/ttyUSB0
```

`crw-rw---- 1 root dialout ... /dev/ttyUSB0` のように出れば OK です。`そのようなファイルやディレクトリはありません` と出たら、ケーブルと電源を確認してください。

## 2. USB の通信設定（つなぐたびに毎回）

USB の通信の待ち時間（`latency_timer`）を短くします。USB を抜き差ししたり PC を再起動したりすると元の値（16）に戻るので、**つなぐたびに** 実行します。

```bash
echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
```

`1` と表示されれば OK です。今の値は次で確認できます。

```bash
cat /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
```

## 3. 起動する

**普通のターミナル（`Ctrl + Alt + T`）** で実行します。RViz が開くので、VSCode の中のターミナルだと落ちます（→ [troubleshooting](troubleshooting.md) の「VSCode のターミナルから起動すると RViz が落ちる」）。

```bash
ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0
```

- 起動すると、**そのときの姿勢のまま各関節に力が入ります**（手で押しても動かなくなる）
- RViz が開き、実機と同じ姿勢のロボットが表示されます
- ターミナルにはログがたくさん流れますが、`[ERROR]` が出続けていなければ大丈夫です

### 起動できたか確かめる

画面だけでは分かりにくいときは、**別のターミナル** で次を実行します。

```bash
# /crane_x7, /controller_manager, /crane_x7_arm_controller, /move_group などが出れば OK
ros2 node list

# 実機の関節の角度が届いているか（position に数字が並べば OK）
ros2 topic echo --once /joint_states
```

## 4. 動かす

起動したターミナルはそのままにして、**別のターミナル** で操作します。

### RViz で決まった姿勢に動かす（最初はこれがおすすめ）

1. 左下の「MotionPlanning」パネルの下のほうにある **Velocity Scaling** を `0.1` くらいにする（ゆっくり動く）
2. 「Planning」タブの「Goal State」で `home`（腕を折りたたんだ待機姿勢）を選ぶ
3. オレンジ色の目標の姿勢を見て、ぶつかるものがないか確かめる
4. 「Plan & Execute」を押す

### サンプルプログラム

```bash
ros2 launch crane_x7_examples example.launch.py example:=gripper_control
```

`example:=` を変えるとほかのサンプルも動かせます（一覧は [simulation.md のサンプルプログラム](simulation.md#サンプルプログラム)）。実機では `use_sim_time:=true` を **付けません**。おすすめの順番は次のとおりです。

| 順番 | example | 動き |
|---|---|---|
| 1 | `gripper_control` | ハンドを開いたり閉じたりする |
| 2 | `pose_groupstate` | `home` → `vertical`（まっすぐ上）→ `home` |
| 3 | `joint_values` | 関節を1つずつ動かす |
| 4 | `cartesian_path` | 手先で円を描く |
| 5 | `pick_and_place` | つかんで、運んで、置く |

> [!WARNING]
> `pose_groupstate` と `pick_and_place` は **最大の速さ** で動きます。腕の届く範囲に何も置かず、すぐ電源を切れるようにしておいてください。

`pick_and_place` は、土台の右下の頂点（上から見て、ロボットの後ろ・右の角）から見て次の位置を使います（X が前、Y が左）。最初は **物を置かずに** 動きだけ確かめると安心です。

| | X | Y | 場所 |
|---|---|---|---|
| つかむ位置 | 0.20 m | 0.00 m | 土台の正面 20 cm |
| 置く位置 | 0.20 m | 0.20 m | 正面 20 cm、そこから左に 20 cm |

## 4×4 を敷き詰める（カメラなし）

決まった位置（置き場）に置いた 4 ピース（I・S・L・L）を、ソルバーの答えどおりに 4×4 のケースへ運びます。**実機ではまだ動かしていません**。最初は必ず 1 動作ずつ確かめてください。

初めて動かす人向けの手順と確認項目は [fill_4x4_check.md](fill_4x4_check.md) にあります。

```bash
ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0 timeout_seconds:=3.0
# 別のターミナルで
ros2 launch tukamukai pick_place.launch.py mode:=fill_4x4 step_by_step:=true speed_scale:=0.3
```

配置は次の図のとおりです（上から見た図。縮尺どおり）。

![fill_4x4 の配置](fill_4x4_layout.png)

**ピースの置き方**：X も Y も 土台の右下の頂点（上から見て、ロボットの後ろ・右の角）から測って、**取っ手の中心** を次の位置に合わせます（X が前、Y が左）。

| 置き場 | ピース | 置き場 X | 置き場 Y | ケースに置く位置 X, Y | 置く向き | 置く順番 |
|---|---|---|---|---|---|---|
| 1 | I | 0.20 m | 0.12 m | 0.230, 0.000 m | 0° | 4 |
| 2 | L | 0.28 m | 0.12 m | 0.275, -0.025 m | -90° | 1 |
| 3 | S | 0.20 m | 0.21 m | 0.270, 0.000 m | -90° | 2 |
| 4 | L | 0.28 m | 0.21 m | 0.265, 0.025 m | 90° | 3 |

**置く順番**（`place_order`、#91）：初期値の `walls_first` は、角から詰めて、すでに置いたピースや枠に**両側から挟まれるすき間に入れる回数**が少なくなる順です。ピースの外形とケースのすき間はほぼ 0 で、置く位置は約 2 mm ずれるので、両側がふさがったすき間に入れると、どちらにずれても当たって乗り上げます。片側だけなら、反対側にずれても当たりません。

- 置くときに挟まれる軸（行の向き・列の向きで、両側がふさがっているか）の数の合計を、全部の順番の中で最小にする（`src/place_order.cpp`、テストは `test/test_place_order.cpp`）。同じなら、角に入るマスが多い → 接する辺が多い → ソルバーの順
- 4×4 では I → L → S → L（合計 5）が L → S → L → I（合計 3）に、8×8 の 16 個では合計 14 が 8 になる
- 起動したときに `[fill] place order (walls_first):` と、ピースごとの `pinched`（挟まれる軸の数）が出る
- 置き場の割り当ては変えない（表の置き場 1〜4 はソルバーの順のまま）。取りに行く順番だけが変わる
- `place_order:=solver` でソルバーの出した順に戻せる

置き場では、4 つとも同じ向き（向き 0°）に置きます。上から見て、前が上、左が左の図です。

```
I:  I I I I     S:  . S S     L:  L L L
                    S S .         L . .
```

**ケース**：マス (0, 0) の外側の角を X = 0.22 m、Y = -0.04 m に合わせます（前 22〜30 cm、左右 ±4 cm）。枠がないときは、80 mm 角のマスを印刷した紙で試せます。

| 引数 | 初期値 | 内容 |
|---|---|---|
| `case_x` `case_y` `case_yaw_deg` | 0.22, -0.04, 0 | ケースの角の位置と向き |
| `place_order` | walls_first | 置く順番。`solver` でソルバーの出した順 |
| `tray_x` `tray_y` `tray_dx` `tray_dy` | 0.20, 0.12, 0.08, 0.09 | 置き場の先頭の位置と間隔 |
| `tray_piece_deg` | 0 | 置き場のピースの向き |
| `pick_z` | 0.106 | つかむ高さ（手首の付け根）[m]。11/30 に実機で決めた。0.103 では手前の爪が土台をつかんだので 0.106 に変更（11/30）。0.103 のとき指先は机から約 13.5 mm、取っ手の把持部は 13〜25 mm。(0.25, 0)・手の向き -90° で測った値。11/9 の 0.119 は届かず、11/16 の 0.089 は指先が机に当たった |
| `fill_release_dz` | 0.007 | つかむ高さよりこれだけ上で離す [m] |
| `grasp_tilt_front_deg` | -1.5 | つかむために下ろすときの手の傾きの目標 [deg]。指先が前へ傾くと正（#80） |
| `grasp_check_min_deg` | 0.0 | 握ったあと、指の角度がこれより小さければ空振りとみなして止める [deg]。0 なら角度を表示するだけ。表示された角度（取っ手あり・なし）を見て決める |
| `fill_place_open_deg` | 5 | 離すときの指の角度。20° だととなりの取っ手に当たる計算 |
| `fill_lift_dz` | 0.08 | 持ち上げる高さ [m] |
| `lift_speed` | 0.02 | ピースの近く（つかむために下ろす・置く）をまっすぐ動かす速さ [m/s] |
| `carry_speed` | 0（= `lift_speed`） | ピースから離れたところ（真上での位置合わせ・持ち上げる・横へ運ぶ・離れる）をまっすぐ動かす速さ [m/s] |

**速さについて**：1 個にかかる時間の大半は、手をまっすぐ動かす区間です（Mock で 1 個約 29 秒のうち約 25 秒）。この区間は `lift_speed` と `carry_speed` で決まり、`speed_scale` は関節で動く区間（撮影姿勢やピースの真上へ）にしか効きません。速くしたいときは、まず `carry_speed` を 0.03 → 0.04 → 0.05 と段階的に上げます。ピースの近くの `lift_speed` は、ずれや揺れが置く位置に効くので遅いままにします。Mock（速さ 0.5、決め打ちの置き場）では、`carry_speed:=0.05` で 4 個が 125 秒 → 85 秒になった（2026-11-30）。実機ではまだ試していない（11/16 に `speed_scale` 1.0 で通信エラーが出たので、上げるときは様子を見ながら）。起動時に `[speed]` の行で、使っている速さが出ます。

動き出す前に、全部のピースに手が届くかを確かめます。届かないときや、手首が 1 回も回らないときは、動かずに止まります。

### 認識の結果からつかむ（`piece_source:=tf`）

置き場を決め打ちにせず、認識のノードが見つけたピースの位置と向きからつかみます。認識のノードは、見つけたピースごとに **tf のフレーム** を出します（お手本の `color_detection` が `target_0` を出すのと同じやり方）。

| 決まり | 内容 |
|---|---|
| フレーム名 | `piece_<種類>_<番号>`。例：`piece_I_0`、`piece_S_0`、`piece_L_0`、`piece_L_1`。同じ種類は 0, 1, … と番号を振る |
| 親のフレーム | `base_link`（`camera_color_optical_frame` などから出してもよい。tf2 が `base_link` に直す） |
| 位置 | **取っ手の中心**（ピースの重心の真上）。高さ（z）は使わない |
| 向き | ピースの yaw（上から見て反時計回り、[docs/interfaces.md](interfaces.md)）。基準の向き（ソルバーの形）で 0。L は左右非対称なので 360° 区別する。I・S は 180° 違ってもよい |
| 時刻 | 撮った画像の時刻にする。`tf_max_age_sec`（5 秒）より古い tf は使わない |

どのピースをどこに置くかは、種類で決めます（L は `piece_L_0` から順に使う）。必要な種類がそろわないときは、何も運ばずに止まり、足りないものを表示します。

**認識のノードがなくても試せます**（偽物の tf を、上の置き場と同じ位置に出す）：

```bash
ros2 launch tukamukai fake_pieces.launch.py
# 別のターミナルで
ros2 launch tukamukai pick_place.launch.py mode:=fill_4x4 piece_source:=tf step_by_step:=true speed_scale:=0.3
```

偽物の位置と向きは `L_1_yaw_deg:=90.0` のように変えられます（`I_0` `S_0` `L_0` `L_1` ごとに `_x` `_y` `_yaw_deg`）。

| 引数 | 初期値 | 内容 |
|---|---|---|
| `piece_source` | tray | `tray`＝決め打ちの置き場、`tf`＝認識のノードの tf |
| `tf_wait_sec` | 5.0 | ピースがそろうまで待つ時間 [s] |
| `tf_max_age_sec` | 5.0 | これより古い tf は使わない [s] |

認識のノードは 1 枚の画像のピースを **同じ時刻** で出します。画像ごとに `piece_L_0` と `piece_L_1` の番号が入れ替わることがあるので、`fill_4x4` は同じ時刻の tf だけをまとめて使います（違う画像の tf を混ぜると、2 つが同じピースを指すおそれがある）。

#### 認識のノード `piece_tf_node.py`

色でピースを見つけ、上の決まりで tf を出すノードです。色の範囲と切り出し方は堀さんの `perception/scripts/colorecog` と同じ（オレンジ＝L、緑＝S、青＝I）、角度は [piece_angle.md](piece_angle.md) と同じ方法です。

```bash
# ターミナル1：実機とカメラ（use_d435:=true が必要。カメラの位置の tf が出る）
ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0 use_d435:=true
# ターミナル2：認識のノード
ros2 run tukamukai piece_tf_node.py
# ターミナル3：見つけたピースと角度を描いた画像を見る
ros2 run rqt_image_view rqt_image_view /piece_tf_node/image
# ターミナル4：アームを撮影姿勢にして止めてから、敷き詰める
ros2 launch tukamukai pick_place.launch.py mode:=fill_4x4 piece_source:=tf step_by_step:=true speed_scale:=0.3
```

- 位置は、取っ手を通るカメラの視線と、ピースの上面の高さ（`plane_z`、初期値 0.005 m）の平面との交点です（深度は使わない）
- **カメラが動いている間（0.3 秒前から 2 mm または 1° 以上動いた画像）は tf を出しません。** 画像の左上に `camera moving` と出ます
- 画像の端に触れているピースや、形がよく重ならない（0.8 未満）ピースは出しません

| 引数（`--ros-args -p 名前:=値`） | 初期値 | 内容 |
|---|---|---|
| `image_topic` | /camera/color/image_raw | カラー画像（カメラ単体で起動したときは /camera/camera/color/image_raw） |
| `camera_info_topic` | /camera/color/camera_info | カメラの情報 |
| `plane_z` | 0.005 | ピースの上面の高さ [m]（base_link から） |
| `min_score` | 0.8 | 形の重なりがこれより小さいピースは出さない |
| `still_window_sec` `still_tolerance_m` `still_tolerance_deg` | 0.3, 0.002, 1.0 | 止まっているとみなす条件 |
| `case_detect` | true | ケースの黒い円を探して tf `tukamukai_case` を出す（下の「ケースをカメラで見つける」） |
| `case_cells` | 4 | ケースの 1 辺のマスの数（4×4 なら 4、8×8 なら 8） |
| `case_cell_m` | 0.020 | 1 マスの大きさ [m] |
| `case_mark_z` | 0.010 | 黒い円の面（すり鉢の底）の高さ [m]（base_link から。11/30 に定規で 10 mm） |
| `case_yaw_deg` | 0.0 | ケースの向きの目安 [deg]。90° 回して置いても同じマスになるので、これに近い向きを選ぶ |

**確かめたこと（Mock）**：録画（2026-10-26）を流し、仮のカメラの位置（前 25 cm・高さ 35 cm から真下）と D435 の標準的なカメラの情報を与えて、`fill_4x4`（`piece_source:=tf`）で 4 ピースとも最後まで通った。実機ではまだ試していない。

#### 中間発表のデモ（1 つのコマンドで、撮り直しながら）

当日の手順と確認項目は [demo_midterm.md](demo_midterm.md) にまとめてあります。

`demo_4x4.launch.py` で、認識のノード・デモの画面・`fill_4x4`（`piece_source:=camera`）をまとめて起動します。**Enter なしで通しで動きます。**

**デモの画面**（`demo_view.py`、#35）：左に認識した画像（ピースとケースを描いたもの）、右にソルバーの解の盤面を並べた 1 枚の画像を `/demo_view/image` に出し、`rqt_image_view` で見せます。

- 盤面はテトリスの色。置いたピースは濃く、今運んでいるピースは白い枠が点滅、まだのピースは色の縁と置く順番の番号だけ。止まったら赤い枠と「N 個目で止まりました」
- 盤面の向きは、撮影姿勢 B のカメラ画像と同じ（上がロボット側、右がロボットの左）
- `fill_4x4` が解と進み具合を `/tukamukai/plan`（`std_msgs/String`、JSON）に出し、それを読んで描く。決め打ちの置き場（`piece_source:=tray`）でも出るので、`ros2 run tukamukai demo_view.py` と `ros2 run rqt_image_view rqt_image_view /demo_view/image` を別に起動すれば、カメラなしでも盤面だけ見せられる
- 全画面で見せるときは `rqt_image_view` のウィンドウを最大化するか、`ros2 run tukamukai demo_view.py --ros-args -p show_window:=true`
- 日本語のフォント（`fonts-noto-cjk`）がない PC では、英語で出る

```bash
# ターミナル1：実機とカメラ
ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0 use_d435:=true
# ターミナル2：デモ
ros2 launch tukamukai demo_4x4.launch.py
```

`piece_source:=camera` では、1 個ごとに次を繰り返します。

1. **撮影姿勢 A**（手を真下に向けて、置き場を見る）へ動く
2. 止まってから撮った画像（着いてから `observe_settle_sec` = 1 秒より後）で、次に置く種類のピースを探す。**ケースの中（周り 1 cm を含む）のピースは、置いたものとみなしてつかまない**
3. そのピースをつかんで、置く向きまで手首を回して置く

置き終わったら **撮影姿勢 B**（ケースを見る）で 3 秒止まってから、ホーム姿勢に戻ります。毎回撮り直すので、ピースが少し動いても次の画像の位置を使えます。RViz で撮影姿勢にしておく必要はありません。

撮影姿勢は [config/observation_pose.yaml](../config/observation_pose.yaml) にあります（2026-11-08、実物の D435 の画角で計算し、Mock で届くことを確認）。

| 姿勢 | ハンド（真下向き） | 写る範囲 |
|---|---|---|
| A：置き場 | x 0.29・y 0.17・高さ 0.30 m | 前 0.14〜0.35 m × 左 0.00〜0.28 m |
| B：ケース | x 0.31・y 0.02・高さ 0.30 m | 前 0.16〜0.37 m × 左 -0.15〜0.13 m |

**置く位置は、`demo_4x4.launch.py` を起動したときに表示されます**（「この位置に置いてください」）。ケースはマス (0, 0) の外側の角を (0.22, -0.04)、ピースの取っ手の中心を I (0.21, 0.11)・S (0.29, 0.11)・L (0.21, 0.20)・L (0.29, 0.20)（ロボットの座標 [m]）。定規で置くときの目安も表示されます。認識画像のラベル「-> (x, y)」で確かめてから動かします（2026-11-16）。

**ピースは置き場（前 0.17〜0.31 m × 左 0.09〜0.23 m）に詰めて置きます。** 画像の端に触れたピースは認識しません。

| 引数 | 初期値 | 内容 |
|---|---|---|
| `step_by_step` | false | true にすると 1 動作ずつ Enter で確かめる（xterm が開く） |
| `speed_scale` | 0.3 | 速さ |
| `view` | true | 確認用の画像を出す |
| `observe_x` `observe_y` `observe_z` | 0.24, 0.17, 0.30 | 撮影姿勢 A のハンドの位置 [m]。2026-11-16 に x を 0.29 → 0.24 に変えた（届く範囲を写すため） |
| `show_x` `show_y` `show_z` `show_at_end` | 0.31, 0.02, 0.30, true | 撮影姿勢 B と、最後に B へ動くか |
| `observe_wait_sec` | 5.0 | 撮影姿勢 A で、次のピースが見つかるまで待つ時間 [s] |
| `refine_max_iter` | 2 | つかむ前に、ピースの真上（持ち上げる高さ）で撮り直して位置と向きを直す回数。0 で撮り直さない |
| `grasp_check_min_deg` | 0.0 | 握ったあと、指の角度がこれより小さければ空振りとみなして止める [deg]。0 なら角度を表示するだけ |
| `pick_z` | 0.106 | つかむ高さ（手首の付け根）[m]。0.103 では手前の爪が土台をつかんだので 0.106 に変更（11/30） |
| `plane_z` | 0.005 | ピースの上面の高さ [m] |
| `lift_speed` `carry_speed` | 0.02, 0（= `lift_speed`） | まっすぐ動かす速さ [m/s]：ピースの近く・離れたところ（上の「速さについて」） |
| `case_x` `case_y` `case_yaw_deg` | 0.22, -0.04, 0 | ケースの角の位置と向き |
| `case_source` | fixed | camera にすると、始めにカメラでケースを見つけ、その位置に置く（下） |
| `case_cells` `case_mark_z` | 4, 0.010 | ケースのマスの数、黒い円の面の高さ [m]（認識のノードに渡す） |
| `place_order` | walls_first | 置く順番（上の「4×4 を敷き詰める」）。`solver` でソルバーの出した順 |

ピースが見つからずに止まったときは、最後に見えていたピースの一覧（位置と、ケースの中とみなしたか）が表示されます。

**確かめたこと（Mock、2026-11-08）**：ロボットのモデルから計算したカメラの位置（実測したハンドとカメラの関係）と実測の画角を使い、録画（2026-10-26）の画像の時刻を今に付け替えて流した。`demo_4x4.launch.py` で 4 ピースとも、撮り直しながら最後まで置けた（速さ 1.0 で約 150 秒）。実機ではまだ試していない。

#### ケースをカメラで見つける（`case_source:=camera`）

ケースのマスには、すり鉢の底に黒い円が 1 マスおき（市松の並び）に塗ってあります（4×4・8×8 とも。円の大きさはケースごとに違う）。認識のノードが、この円の並びからケースの位置と向きを求めて、tf `tukamukai_case` を出します。

```bash
ros2 launch tukamukai demo_4x4.launch.py case_source:=camera
```

1. 始めに **撮影姿勢 B** へ動き、止まってから撮った画像の `tukamukai_case` を待つ（`observe_wait_sec` まで）
2. 見つかったら `[fill] case found: corner (x, y) yaw ...`（カッコ内は決め打ちの値）と出て、その位置を置く場所の基準にする
3. 見つからなければ止まる。`case_source:=fixed`（初期値）なら、今までどおり `case_x` `case_y` を使う

- **ケースは空にしておく。** ピースを置くと円が隠れるので、始めに 1 回だけ見る
- 確認用の画像に、円（使った円は緑、使わなかった円は赤）、マスの格子（ピンク）、`case (x, y) 向き dots 使った数/円の数 rms ずれ` が描かれる。格子がすり鉢にそろっていれば OK
- 出てこないとき：画像に `case: N dots, no 4x4 pattern` と出る → ケース全体が写っているか、円が暗く写っているか（照明の反射）を見る
- 求め方（`src/case_dots.py`）：黒くて丸い領域を探す → 机の高さ（`case_mark_z`）に投影 → となりの円（斜めに √2 マス）の向きからマスの向きを出す → 「20 mm 間隔・1 マスおき・n×n」に重ねて、ずれが最小になる位置を求める。円の大きさは使わない。ケースの外の黒い点は捨てる。テストは `test/test_case_dots.py`
- tf `tukamukai_case`：マス (0, 0) の外側の角（x・y が最小のマス）、向きはケースの x 軸（行の向き）。`fill_4x4` の決め打ちの `case_x` `case_y` `case_yaw_deg` と同じ意味

**確かめたこと（2026-11-30）**：ケースの写真 2 枚（4×4・8×8）で、格子がすり鉢にそろった（円 8/8 個・32/32 個）。Mock で、ずらしたケースの tf を出して `fill_4x4` を動かし、置く位置がそのケースに移って最後まで通った。**実機のカメラではまだ試していない。**

#### ケースの枠の黒い 2 辺（向きと角を決める・円が隠れても見つける）

ケースの枠の上の面は、**手前と右の 2 辺が黒く**塗ってあります（2026-12-07）。黒い 2 辺が交わる角は、ロボットと同じ向きで見た右下（手前の右）で、**マス (0, 0) の外側の角**（tf `tukamukai_case` の原点）と同じです。ケースはこの角を手前の右にして置きます。

認識のノードは次の順で探します（`src/case_rim.py`、テストは `test/test_case_rim.py`）。確認用の画像のラベルの最後に、どれで見つけたかが出ます。

| 表示 | いつ | どうやって |
|---|---|---|
| `dots+rim` | 円が 75% 以上見える | 円で格子を合わせ、4 辺の枠の暗さから黒い 2 辺が交わる角をマス (0, 0) の角にする。**90°・180° 回して置いても、黒い角が (0, 0)** |
| `dots` | 円は見えるが、黒い 2 辺がはっきりしない | 今までどおり、`case_yaw_deg` に近い向きにする（赤い字で注意が出る） |
| `rim+dots` | 円があまり見えない（ピースで隠れた、端で切れた） | 黒くて細い直線のうち直角に交わる 2 本（L の字、黄色の線）で位置と向きを出し、見えている円で位置を直す |
| `rim` | 円が 1 つも見えない | L の字だけで出す（1〜3 mm ずれることがある） |

- ピースを置いたあとでも、黒い L の字が見えていれば見つけられる（合成画像で、円 26 個をピースで隠しても 1 mm 以内）
- 黒い角には黄色の丸が描かれる
- 寸法のパラメータ：`case_inset_m`（枠の外側の角から格子の角まで）、`case_rim_width_m`（枠の上の面の幅）、`case_rim_z`（枠の上の面の高さ、0.016）。負の値なら盤の大きさで決める：8×8 は 4 mm・3 mm（CAD の値 `hardware/case/8x8_case.md`。12/7 に実物でも外形 168 mm・黒い帯 3 mm を確認）、**4×4 は仮の値（5 mm・5 mm）**
- `case_dot_at_origin`（false）：マス (0, 0) に円があるか（8×8・4×4 とも、ない）
- 円が足りないとき（`rim+dots`・`rim`）は、位置の tf だけを出し、カメラの高さの確認と校正（`~/case`）には使わない

**確かめたこと（2026-12-07）**：真下のカメラから見たケースの画像を計算で作って、認識のノードに流した。8×8 を (0.140, −0.080)・0° に置くと (0.140, −0.080)・0.0°、3° にして円 26 個をピースで隠すと (0.140, −0.081)・3.2°（`rim+dots`）、180° 回して置くと (0.300, 0.080)・180.0°（黒い角が原点）。**実機ではまだ**。

#### カメラの取り付け位置の校正（`camera_calib.launch.py`）

認識したピースの位置がずれるときは、まずカメラの取り付け位置（`camera_d415.launch.py` の `mount_x` `mount_y` `mount_z`：ハンドから見たカメラの底のねじの位置）を校正します。定規は使いません。

**なぜ**：取り付け位置のずれは手の向きと一緒に回るので、撮影姿勢 A で合わせても、手の向きが違う真上での撮り直し（refine）ではずれる向きが変わります。11/16 と 11/30 は定規で合わせようとしたが、定規の基準のずれ（約 7 cm）もあって、値が 7 cm も違う 2 通りになった。11/30 にはケースの円から、tf のカメラが約 1 cm 高いこともわかった（PR #94）。

**しくみ**：ケース（黒い円の模様、マスの間隔 20 mm）を机に置いたまま、真上で手の向きを変えて撮ります。ケースは動かないので、取り付け位置が正しければ毎回同じ位置に見えるはず。ずれていると、見える位置が手の向きと一緒に回ります。手の向き 2 通り以上の結果から、横のずれを最小二乗で求めます（`src/camera_calib_math.py`）。高さのずれは、円の間隔とマスの間隔の比から求めます。

```bash
# ターミナル1：アーム
ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0
# ターミナル2：カメラ（今の mount_* のまま。D435 なら camera:=d435）
ros2 launch tukamukai camera_d415.launch.py camera:=d435
# ターミナル3：校正（ケースは空にして、中心を手の真下あたりに置く）
ros2 launch tukamukai camera_calib.launch.py calib_x:=0.26 calib_y:=0.0
```

1. 腕がケースの真上（`calib_x` `calib_y`、高さ `calib_z` = 0.30）で、手の向きを −90°・0°・90°・180°（`calib_yaws_deg`）に変えて 5 秒ずつ止まる。届かない向きは飛ばす（Mock では 0° が届かなかった。3 つで足りる）
2. ターミナル3 に、手の向きごとに見えたケースの中心と、`[calib] ... mount offset ... dx ..., dy ..., dz ... mm` が出て、最後に
   `[calib] now mount_x ... -> try: mount_x:=... mount_y:=... mount_z:=...`
   と出る
3. ターミナル2 を止め、出た値を付けてカメラを起動し直す：`ros2 launch tukamukai camera_d415.launch.py camera:=d435 mount_x:=... mount_y:=... mount_z:=...`
4. もう一度 `camera_calib.launch.py` を動かして、ずれ（dx・dy・dz）が 1〜2 mm 以下になれば終わり。ならなければ 3 をくり返す
5. 決まった値を `launch/camera_d415.launch.py` の `mount_*` の既定値にする（同じマウンタなら D415・D435 で共通）

- 確認用の画像で、4 つの向きのどれでもケースが見つかっている（`case ... dots 8/8`）ことを見る。見つからない向きがあれば、ケースを手の真下に寄せる
- 結果の `residual xy max` は、求めた値で説明しきれない残り。数 mm 以上なら、腕のたわみが向きで変わっているか、ケースが途中で動いた
- カメラの傾きのずれも、同じ高さなら横のずれと同じに見えるので、求めた mount に含まれる。撮影姿勢と大きく違う高さで校正しない（`calib_z` は撮影姿勢と同じ 0.30）
- 計算は Mock で、取り付け位置をわざと (12, −20, 8) mm ずらした見え方を作って、ぴったり当てられることを確かめた（テストは `test/test_camera_calib_math.py`）。**実機ではまだ**

## 4×4 を敷き詰める（カメラあり、2026-12-07 に 4 個とも入った）

詳しい条件・結果・つまずいたことは [tests/2026-12-07_camera_4x4.md](tests/2026-12-07_camera_4x4.md)。

```bash
ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0
ros2 launch tukamukai camera_d415.launch.py camera:=d435 mount_x:=0.0155 mount_y:=0.0114 mount_z:=0.032
ros2 launch tukamukai demo_4x4.launch.py observe_x:=0.27 observe_y:=0.19 case_x:=0.214 case_y:=-0.033 \
  comp_stop_on_fail:=false step_by_step:=true refine_max_iter:=1 refine_stop_on_fail:=false
```

- mount の値は 12/7 の機体（USB の変換器 `FT3HLGD9`）で合わせた値。**機体が変わったら合わせ直す**（上の記録の「カメラの取り付け位置の合わせ方」）
- ケースは外側の角を土台の中心から前 22 cm・右 4 cm に置く
- ピースは撮影姿勢 A から写る左側に。取っ手は土台から 30 cm 以内

## 5. 終了する

1. **アームを手で支える**
2. 起動したターミナルで `Ctrl + C`
3. ロボットの電源を切る

`Ctrl + C` で止めるとモーターの力が弱くなり、アームが自分の重さで垂れ下がります。支えずに止めると、机や土台にぶつかることがあります。

## 動かないとき

[troubleshooting](troubleshooting.md) の「実機」を見てください。特に、**起動はできたのにアームが動かない** ときは、肩の関節が動いてよい範囲から少しはみ出していることがよくあります。
