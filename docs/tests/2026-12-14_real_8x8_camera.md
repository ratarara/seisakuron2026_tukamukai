# 2026-12-14 実機：カメラの取り付け位置を合わせ直し、8×8 カメラありを初めて動かした

- 実施：石川（記録は Claude）
- 機体：USB の変換器 `FT3M9Y7C`（11/30・12/7 と別）、カメラ：**D415**（12/7 は D435）
- コード：PR #115（7c1cbb5）。今は main に入っている

## 1. 最初につまずいたこと

| 何が起きたか | 原因 | どうしたか |
|---|---|---|
| ①が `Failed to read a config file` でロボットに力が入らない | サーボから返事がない（電源・USB） | 挿し直し |
| ②が `No RealSense devices were found!` | カメラが USB につながっていなかった。付いていたのは D435 ではなく D415 | USB 3 のポートに挿し、`camera:=d415` |
| 8×8 カメラなしが 1 個目で止まった（`Failed to sync read from servo motors`） | その瞬間にロボットの USB が抜け、別の変換器 `FT3M9Y7C` がつながった | ①を by-id で起動し直す |
| ①が起動直後に `Communication timeout!` で止まる（数回） | 不明 | 電源を挿し直して①を起動し直す |

→ 実機を始めたら最初にカメラと実機の型を起動の引数に合わせる（PR #116）。

## 2. カメラの取り付け位置（mount）

撮影姿勢 A（手 (0.189, 0.190, 0.33)、手の向き -90°）で L を認識 → その座標に爪を下ろす（高さ 0.15）→ 爪の真ん中と取っ手のずれを目で見る、をくり返した。L は土台の中心から前 17・左 16 cm くらい。

| mount (x, y)（z は 0.032） | 認識した L | 爪のずれ（土台から見て） |
|---|---|---|
| (-0.048, -0.014)（11/16 の値、z 0.0191） | (0.258, 0.195) | （カメラの付け方を間違えていたので使わない） |
| (0.0155, 0.0114)（12/7 の値） | (0.215, 0.141) | 前に 3 cm 行きすぎ |
| (0.0055, 0.0414) | (0.196, 0.149) | 前に 1 cm 行きすぎ、左右ほぼ 0 |
| (0.0055, 0.0514) | (0.188, 0.148) | 前・左が 1 cm 足りない |
| (0.0005, 0.0464) | (0.192, 0.155) | 前 1 cm・左 0.5 cm 足りない |

- 同じような値でも ±1 cm ばらつく（認識のばらつきと目で見る誤差）。これより細かくは詰まらないので、**平均をとって `mount_x:=-0.002 mount_y:=0.044 mount_z:=0.032`** にした
- 12/7 の値（12/7 の機体・D435）では前に 3 cm ずれた。機体かカメラが変わると合わせ直しが要る

## 3. 8×8 カメラあり（ケースもカメラで見つける）

```bash
ros2 run tukamukai piece_tf_node.py --ros-args -p case_cells:=8 -p case_mark_z:=0.013 -p case_rim_z:=0.018
ros2 launch tukamukai pick_place.launch.py mode:=fill_4x4 piece_source:=camera case_cells:=8 case_source:=camera \
  observe_x:=0.189 observe_y:=0.190 observe_z:=0.33 observe2:=true observe2_x:=0.189 observe2_y:=-0.190 observe2_z:=0.33 \
  down_elbow_min_deg:=-150.0 max_reach:=0.0 refine_max_iter:=1 refine_hand_yaw:=observe refine_z:=0.246 \
  refine_stop_on_fail:=false fill_lift_dz:=0.14 planar_tol_deg:=10.0 fill_release_dz:=0.009 \
  comp_max_iter:=4 comp_stop_on_fail:=false step_by_step:=false
```

（`fill_release_dz:=0.009`：ケースの下に滑り止めを敷いたので、置く高さを 2 mm 上げた。つかむ高さはそのまま）

| 何が起きたか | ログ | 考えられる原因 |
|---|---|---|
| 動く前のチェックで止まった | `a tray or placement handle exceeds max_reach 0.300 m` | ケースをカメラで見つける前に、既定の位置 (0.22, -0.04) で 8×8 の置く位置を計算している → `max_reach:=0` で外した |
| ケースを 90° 回った向きで見つけた | `case found: corner (0.279, -0.082) yaw 90.5 deg` | 黒い角（マス (0, 0) の角）は手前の右なのに、奥の右を角とした |
| O（1 個目）のつかむ位置がずれた | `no O at observation pose A` → `O found at observation pose A2` | mount は A（左）で合わせた。A2（右）では合わせていない |
| 撮り直しの結果が使われなかった | `O not seen within 30.0 mm from above (3 pieces seen)` | 真上で写ったが、A2 の結果と 3 cm 以上違った |
| O を置く位置が土台から見て前・左に 2 cm 足りない | | ケースの位置（カメラ）がずれた |
| 2 個目の L で止まった | `piece_L_0 at (0.133, 0.120) ... out of reach. Put the pieces at x = 0.20-0.30 m` | ピースが土台に近すぎた |

## 次にやること

- ケースは決め打ちにする（`case_source:=fixed case_x:=0.136 case_y:=-0.084 case_wall:=0.004`、黒い角はロボットに近い右）。アームをものさしに (0.136, -0.084)・(0.29, -0.084) で合わせる
- ピースは前 20〜30 cm に置く
- 右の撮影姿勢 A2 でも mount を確かめる。撮り直しの判定を `refine_max_shift:=0.05` にゆるめてみる
- カメラでケースを見つけたとき、黒い角を取り違えた理由（#110）を確かめる
