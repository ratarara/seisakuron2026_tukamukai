# つかむ会（seisakuron2026_tukamukai）

[![build and test](https://github.com/ratarara/seisakuron2026_tukamukai/actions/workflows/build_and_test.yml/badge.svg)](https://github.com/ratarara/seisakuron2026_tukamukai/actions/workflows/build_and_test.yml)

千葉工業大学 未来ロボティクス学科「ロボット設計製作論実習3（2026年度 知能コース）」のチーム「つかむ会」のリポジトリです。

## 概要

CRANE-X7 と RealSense を使って、机の上にばらまいたテトリミノ型のピースを認識・把持し、8×8マスのケースにぴったり詰めるパズルを解くロボットを作りました。

1. ケースの黒い円の模様と枠の黒い 2 辺で、ケースの位置と向きを求める（同じ円でカメラの取り付け位置も校正する）
2. 色（HSV）と形で、7 種類のピースの種類と位置・向きを認識する
3. ソルバーで枠を埋める配置と、置く順番を求める
4. CRANE-X7 でピースを順につかみ、指定の位置・向きに置く（つかむ前に真上から撮り直して位置を直す）

- 実機の記録：[docs/tests/](docs/tests/)

## デモ動画

ロボットがピース 16 個を 1 個ずつつかみ、8×8 のケースに詰める様子です（約 1 分）。
途中までは 16 倍速、最後の 1 個は実際の速さです。

https://github.com/user-attachments/assets/7ecbc06a-d3e8-4dd4-9a7a-5e97e1127285

## システム構成

![システム構成図：RealSense のカラー画像から、画像取得、認識・判断、座標変換、動作計画の順に処理し、CRANE-X7 を動かす](docs/images/system_diagram.png)

## 動作環境

- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- CRANE-X7（7軸マニピュレータ）
- Intel RealSense（D435 / D435i / D415。カラー画像だけを使い、深度は使わない）

## セットアップ

ROS 2 Jazzy をまだ入れていない人は、先に [ROS 2 環境構築](docs/ros2_setup.md) を済ませてください。

> [!WARNING]
> `sudo` を含むコマンドは **1行ずつ** 貼り付けてください。まとめて貼り付けると、パスワードを聞かれている間に次の行がパスワードとして読み込まれ、残りが実行されません。

**1. このリポジトリと CRANE-X7 パッケージの取得**

```bash
cd ~/ros2_ws/src
git clone https://github.com/ratarara/seisakuron2026_tukamukai.git

# CRANE-X7 の ROS 2 パッケージ（rt-net）
git clone -b $ROS_DISTRO https://github.com/rt-net/crane_x7_ros.git
git clone -b $ROS_DISTRO https://github.com/rt-net/crane_x7_description.git
```

**2. 依存パッケージのインストール**（1行ずつ実行。`rosdep install` は時間がかかります）

```bash
# rosdep をまだ初期化していない人だけ（"already exists" と出たら初期化済み）
sudo rosdep init
rosdep update
```

```bash
sudo apt install -y ros-jazzy-realsense2-camera
```

```bash
cd ~/ros2_ws && rosdep install -r -y -i --from-paths src
```

最後に `#All required rosdeps installed successfully` と出れば OK です。

**3. CRANE-X7 の USB ポートを使えるようにする**（最初の1回だけ。ログアウト→ログインし直すと有効になります）

```bash
sudo usermod -aG dialout $USER
```

**4. ビルド**

```bash
cd ~/ros2_ws
colcon build --symlink-install
source ~/ros2_ws/install/setup.bash
```

`Summary: 〇 packages finished` と出れば成功です。crane_x7_examples で `Policy CMP0144 is not set` という警告が出ますが、無視して大丈夫です。

**5. 動作確認**（ロボットなしでできる範囲）

```bash
# CRANE-X7・RealSense・tukamukai のパッケージが表示されれば OK
ros2 pkg list | grep -E "^crane_x7|^realsense2|^tukamukai"
```

ロボットがなくても、Gazebo のシミュレーションで CRANE-X7 を動かせます（初回はモデルのダウンロードに時間がかかります）。

```bash
ros2 launch crane_x7_gazebo crane_x7_with_table.launch.py
```

使い方（RViz での操作、サンプルの動かし方）は [docs/simulation.md](docs/simulation.md) にあります。

ここまでの手順は、ロボットやカメラをつながなくてもできます。実際に行ったときの記録は [docs/notes/setup-log-2026-10-02.md](docs/notes/setup-log-2026-10-02.md) にあります。

実機（CRANE-X7 本体）をつないで動かす手順は [docs/real_robot.md](docs/real_robot.md) にあります。

ソフトの全体の設計は [docs/software_design.md](docs/software_design.md) にあります。

RealSense を使えるときに rosbag で記録しておき、カメラなしで認識を作る手順は [docs/recognition_without_camera.md](docs/recognition_without_camera.md) にあります。

うまくいかないときは [docs/troubleshooting.md](docs/troubleshooting.md) を見てください。

## 使い方

実機をつなぐときは、先に USB の設定が必要です（→ [docs/real_robot.md](docs/real_robot.md)）。ケース・ピースの置き方、引数の意味、うまくいかないときの直し方も docs/real_robot.md にあります。

```bash
# ターミナル1：実機の起動（use_d435 は付けない。カメラは main.launch.py が起動する）
ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0

# ターミナル2：デモ（カメラ・認識・デモの画面・つかんで置く動きをまとめて起動）
ros2 launch tukamukai main.launch.py board:=8x8   # 最終発表の 8×8（16 個）
ros2 launch tukamukai main.launch.py board:=4x4   # 中間発表の 4×4（4 個）
ros2 launch tukamukai main.launch.py board:=auto  # ケースを見て 4×4 か 8×8 かを決める
```

- `board` は必ず付ける（付けないと止まる）。カメラの型（D415 / D435）は自動で見分ける
- デモの引数はそのまま付けて渡せる（例：`board:=8x8 carry_speed:=0.04`）
- `player_prefill:=true`（8×8）：人が好きなピースを 3 個、ケースの好きなマスに置き、ロボットがそれを読んで残りを解いて置く
- カメラを付け直したら、取り付け位置を校正する：`ros2 launch tukamukai camera_calib.launch.py`

ロボット・カメラなしで試せるもの：

```bash
# ソルバーだけ試す
ros2 run tukamukai solver_demo

# ソルバーの解を RViz で立体のアニメーションにする（docs/simulation.md）
ros2 launch tukamukai solver_viz.launch.py              # 4×4
ros2 launch tukamukai solver_viz.launch.py preset:=8x8  # 8×8
```

ロボットを Mock（`demo.launch.py use_mock_components:=true`）で起動すると、腕の動きだけを画面の上で確かめられます。

## ディレクトリ構成

```
seisakuron2026_tukamukai/
├── README.md              # このファイル
├── LICENSE                # ライセンス（GPL-3.0）
├── CLAUDE.md              # Claude Code 向けのプロジェクトメモ
├── .gitignore             # Git で管理しないファイルの一覧
├── package.xml            # ROS 2 パッケージの情報と依存関係
├── CMakeLists.txt         # ビルドの設定
├── .github/workflows/
│   └── build_and_test.yml  # PR のたびにビルドとテストを自動で行う
├── include/tukamukai/     # ヘッダ（ROS に依存しない処理。使い方の説明つき）
├── src/
│   ├── pick_place_node.cpp  # 司令塔と動作：解いて、撮影姿勢で見て、つかんで置く
│   ├── piece_tf_node.py   # 認識：ピースとケースを見つけて tf で出す
│   ├── demo_view.py       # デモの画面
│   ├── camera_calib.py    # カメラの取り付け位置の校正
│   ├── solver.cpp         # ソルバー
│   └── ...                # 座標の変換・置く順番・手の向きなど（docs/files.md）
├── launch/
│   ├── main.launch.py     # デモの入口（board:=4x4 / 8x8 / auto）
│   ├── demo_4x4.launch.py・demo_8x8.launch.py  # 4×4・8×8 のデモの設定
│   ├── camera_d415.launch.py  # カメラ（D415 / D435）とその位置
│   ├── camera_calib.launch.py # カメラの取り付け位置の校正
│   ├── pick_place.launch.py   # 動作のノードだけ（試験用のモードもここから）
│   └── solver_viz.launch.py   # ソルバーの解の表示
├── config/
│   ├── tray_8x8.yaml      # 8×8 のピースの置き場
│   ├── observation_pose.yaml  # 撮影姿勢
│   └── solver_viz*.rviz   # ソルバーの解を表示する RViz の設定
├── test/                  # テスト（gtest・pytest）
├── docs/
│   ├── real_robot.md      # 実機の動かし方（デモの手順はここ）
│   ├── tests/             # 実機の試験の記録
│   ├── minutes/           # 議事録
│   ├── development.md     # 進捗管理・開発ルール
│   ├── files.md           # 各ファイルの説明
│   └── ...                # 環境構築・設計・調査メモなど
├── perception/            # 認識（RealSense・OpenCV）の試作の置き場（堀さん）
│   ├── README.md          # 置き方と、本番のノードへの移し方
│   ├── scripts/           # 試作のコード
│   ├── samples/           # テスト用の写真など（小さいもの）
│   └── notes/             # 試した結果のメモ
└── hardware/              # ハードのデータ（CAD・STL・設計値）
    ├── README.md          # 置き方とブラウザからの上げ方
    ├── dimensions.md      # 設計値の一覧
    ├── handle/            # 取っ手
    ├── prototypes/        # 1マス分の試作
    ├── pieces/            # ピース7種類
    └── case/              # ケース
```

## ライセンス・謝辞

- 本リポジトリは [GNU General Public License v3.0](LICENSE)（GPL-3.0-or-later）で公開しています。改変したものを配るときは、ソースコードを公開し、同じライセンスにしてください
- Copyright (C) 2026 つかむ会（比屋根佳歩、石川奈々美、堀円香、キジュンウ）
- 本リポジトリは以下を利用しています。
  - [rt-net/crane_x7_ros](https://github.com/rt-net/crane_x7_ros)：Apache License 2.0
  - [rt-net/crane_x7_description](https://github.com/rt-net/crane_x7_description)：RT社の独自ライセンス（[LICENSE](https://github.com/rt-net/crane_x7_description/blob/HEAD/LICENSE)）。研究開発目的での使用は許諾されていますが、商業目的での使用には RT社への問い合わせが必要です
- 参考にしたもの
  - バナナ班の `color_sorting.cpp`（[ymgchi/crane_x7_ros](https://github.com/ymgchi/crane_x7_ros) の humble ブランチ、Apache License 2.0）：ピースの真上へ動いてから撮り直し、近くから見た位置と角度でつかむ（[docs/tests/2026-11-16_refine_grasp.md](docs/tests/2026-11-16_refine_grasp.md)）
  - `crane_x7_examples` の `color_detection`・`pick_and_place_tf`（rt-net/crane_x7_ros）：色でものを見つけて tf で出し、それを読んでつかむ流れ

© 2026 つかむ会（比屋根佳歩、石川奈々美、堀円香、キジュンウ）
