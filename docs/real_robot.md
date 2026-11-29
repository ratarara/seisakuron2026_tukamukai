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

`pick_and_place` は、ロボットの土台の中心から見て次の位置を使います（X が前、Y が左）。最初は **物を置かずに** 動きだけ確かめると安心です。

| | X | Y | 場所 |
|---|---|---|---|
| つかむ位置 | 0.20 m | 0.00 m | 土台の正面 20 cm |
| 置く位置 | 0.20 m | 0.20 m | 正面 20 cm、そこから左に 20 cm |

## 5. 終了する

1. **アームを手で支える**
2. 起動したターミナルで `Ctrl + C`
3. ロボットの電源を切る

`Ctrl + C` で止めるとモーターの力が弱くなり、アームが自分の重さで垂れ下がります。支えずに止めると、机や土台にぶつかることがあります。

## 動かないとき

[troubleshooting](troubleshooting.md) の「実機」を見てください。特に、**起動はできたのにアームが動かない** ときは、肩の関節が動いてよい範囲から少しはみ出していることがよくあります。
