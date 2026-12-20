# つかむ会（seisakuron2026_tukamukai）

[![build and test](https://github.com/ratarara/seisakuron2026_tukamukai/actions/workflows/build_and_test.yml/badge.svg)](https://github.com/ratarara/seisakuron2026_tukamukai/actions/workflows/build_and_test.yml)

千葉工業大学 未来ロボティクス学科「ロボット設計製作論実習3（2026年度 知能コース）」のチーム「つかむ会」のリポジトリです。

## 概要

CRANE-X7 と RealSense を使って、机の上にばらまいたテトリミノ型のピースを認識・把持し、8×8マスのケースにぴったり詰めるパズルを解くロボットを作ります。

1. ケースの黒い円の模様と枠の黒い 2 辺で、ケースの位置と向きを求める（同じ円でカメラの取り付け位置も校正する）
2. 色（HSV）と形で、7 種類のピースの種類と位置・向きを認識する
3. ソルバーで枠を埋める配置と、置く順番を求める
4. CRANE-X7 でピースを順につかみ、指定の位置・向きに置く（つかむ前に真上から撮り直して位置を直す）

- デモ動画：（最終発表後に追加）
- 実機の記録：[docs/tests/](docs/tests/)

### できたこと（2026-12-21 の最終発表の時点）

| 目標 | 結果 | 記録 |
|---|---|---|
| 4×4 を 4 個（I・S・L・L）で埋める（中間発表） | 実機で、カメラありで 4 個とも入った（2026-12-07） | [docs/tests/2026-12-07_camera_4x4.md](docs/tests/2026-12-07_camera_4x4.md) |
| 7 色・7 種類のピースを見分ける | 色と形で見分けられた | [docs/real_robot.md](docs/real_robot.md) |
| 8×8 を 16 個で埋める（最終発表） | 実機で、カメラありで 16 個とも置けた（2026-12-19、約 8 分 10 秒。1 回）。つかむときのずれは残っている | [docs/tests/2026-12-19_real_8x8_all16.md](docs/tests/2026-12-19_real_8x8_all16.md) |
| 人が好きな所に置いた 3 個から解く | 実機で読み取って解き、残り 13 個を置き終えた（1 回）。カメラで見つけたケースの位置が約 1 cm ずれ、大半がきれいに入らなかった | [docs/real_robot.md](docs/real_robot.md) の `player_prefill` |

残っている課題：ケースの位置をカメラで見つけると約 1 cm ずれる。ほかのピースとの干渉や、置くときの衝撃で、ケースが少しずつずれる。

## メンバー

| 名前 | GitHub | 担当 |
|------|--------|------|
| 比屋根佳歩 | [@ratarara](https://github.com/ratarara) | D：司令塔・統合（ソルバー、ノード間のデータ形式、全体をつなぐ） |
| 石川奈々美 | [@73lkj](https://github.com/73lkj) | C：動作（MoveIt でつかんで置く、撮影姿勢への移動） |
| 堀円香 | [@s25c1099](https://github.com/s25c1099) | B：認識（RealSense と OpenCV でピースとケースの位置を求める） |
| キンジュンウ | [@s25c1032xl-cpu](https://github.com/s25c1032xl-cpu) | A：ハード＋ソフトウェアの動作確認（取っ手・ピース・ケースの設計と印刷、カメラのマウンタ、各プログラムのテストと記録） |

担当ごとに作るものは [docs/software_design.md](docs/software_design.md) を見てください。

## 動作環境

- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- CRANE-X7（7軸マニピュレータ）
- Intel RealSense（深度カメラ）

## セットアップ

ROS 2 Jazzy と GitHub の設定がまだの人は、先に [ROS 2 環境構築](docs/ros2_setup.md) を済ませてください。

ここまでの手順は、ロボットやカメラをつながなくてもできます。実際に行ったときの記録は [docs/notes/setup-log-2026-10-02.md](docs/notes/setup-log-2026-10-02.md) にあります。

> [!WARNING]
> `sudo` を含むコマンドは **1行ずつ** 貼り付けてください。まとめて貼り付けると、パスワードを聞かれている間に次の行がパスワードとして読み込まれ、残りが実行されません。

**1. このリポジトリと CRANE-X7 パッケージの取得**

```bash
cd ~/ros2_ws/src
gh repo clone ratarara/seisakuron2026_tukamukai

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

実機（CRANE-X7 本体）をつないで動かす手順は [docs/real_robot.md](docs/real_robot.md) にあります。

ソフトの全体の設計と、担当ごとに作るものは [docs/software_design.md](docs/software_design.md) にあります。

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
│   └── ...                # 座標の変換・置く順番・手の向きなど（下の表）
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

### 各ファイルの説明

**ドキュメント**

| ファイル | 役割 | 詳細・いつ触るか |
|---|---|---|
| `README.md` | リポジトリの説明書 | 概要・セットアップ・使い方・ルールをまとめたもの。GitHub のトップに表示される。手順や構成が変わったら更新する |
| `CLAUDE.md` | Claude Code 向けのメモ | やりたいこと、処理の流れ、ソルバーの制約、ハードの案、開発ルール、TODO。Claude Code が作業前に読む。方針が決まったら更新する |
| `LICENSE` | ライセンスの本文 | GNU General Public License v3.0。誰でも使う・改変する・配ることができる。ただし、改変したものを配るときは、ソースコードも公開し、同じ GPL-3.0 にする必要がある |
| `docs/ros2_setup.md` | ROS 2 環境構築手順 | 何も入っていない Ubuntu 24.04 に ROS 2 Jazzy の開発環境を作る手順。新しいメンバーや PC の再インストール時に使う |
| `docs/recognition_without_camera.md` | カメラなしで認識を作る手順 | RealSense で rosbag を記録し、その記録と写真で HSV のしきい値・輪郭・ロボットの座標への変換を作る。カメラを使える時間が限られているときに使う |
| `docs/real_robot.md` | 実機の動かし方 | 実機の起動、4×4・8×8 のデモの手順と引数、ケースの見つけ方、カメラの校正、速さの設定、止まったときの直し方 |
| `docs/software_design.md` | ソフトの設計 | ノードの分け方、担当、データの形式 |
| `docs/tests/` | 実機の試験の記録 | 日付ごとに、条件と結果を表で残す |
| `docs/troubleshooting.md` | つまずいたことと解決方法 | 環境構築・実機・カメラでつまずいたこと |
| `docs/notes/`・`docs/minutes/` | 調査メモ・議事録 | 調べたことと、決めたこと（判断の理由も） |

**ROS 2 パッケージの設定**（パッケージ名 `tukamukai`、C++ 用の ament_cmake）

| ファイル | 役割 | 詳細・いつ触るか |
|---|---|---|
| `package.xml` | パッケージの情報 | 名前・説明・管理者・ライセンス・依存パッケージ（`rclcpp`、`realsense2_camera` など）。`rosdep install` はここを見て必要なものを入れる。**新しいパッケージを使うときは依存を追加する** |
| `CMakeLists.txt` | ビルドの設定 | どのファイルをコンパイルして、何をインストールするかを書く。**ノードを作ったら `add_executable` と `install(TARGETS ...)` に追加する**（追加しないと `ros2 run` で起動できない）。使うパッケージは `find_package` と `ament_target_dependencies` にも書く |
| `.gitattributes` | Git でのファイルの扱い | STL や STEP などの CAD データを、PR で差分表示しないようにする |
| `.github/workflows/build_and_test.yml` | 自動テスト（GitHub Actions） | PR を出したときと main に入ったときに、GitHub がビルドとテストを自動で行う。結果は PR の下と「Actions」タブに出て、README の一番上のバッジが緑なら通っている。**赤（失敗）のときはマージしない** |
| `.gitignore` | Git の除外設定 | ビルドで生成される `build/` `install/` `log/`、動画や rosbag などの大きいファイルをコミットしないようにする |

**プログラム**（C++17）

| ファイル | 役割 | 詳細・いつ触るか |
|---|---|---|
| `include/tukamukai/` | ヘッダファイル置き場 | 関数やクラスの宣言を書く。ほかのファイルから `#include "tukamukai/〇〇.hpp"` で使う |
| `include/tukamukai/solver.hpp` | ソルバーのヘッダ | `solve()`（盤面を埋める配置を探す）、`render()`（文字で表示）、`Placement`（種類・回転角・マス・重心）の宣言。座標と回転角の決まりもここに書いてある |
| `src/` | ソースファイル置き場 | 処理の中身と、各ノードの `main` を書く |
| `src/solver.cpp` | ソルバーの実装 | 手持ちのピースで盤面を埋める配置を探す。ROS に依存しないライブラリ `tukamukai_solver` としてビルドされ、ほかのノードからも使える |
| `include/tukamukai/board_geometry.hpp`・`src/board_geometry.cpp` | 座標の変換（#31） | ソルバーの配置（マスと回転角）を、ケース座標とロボット座標（`base_link`）の位置・向きに直す。ROS に依存しないライブラリ `tukamukai_geometry`。座標の決まりは docs/interfaces.md と同じ |
| `src/solver_viz.cpp` | ソルバーの解の表示 | 解を RViz に立体で出し、ピースを順に運ぶアニメーションにする。`ros2 launch tukamukai solver_viz.launch.py` で起動。使い方は docs/simulation.md |
| `src/solver_demo.cpp` | ソルバーのデモ | `ros2 run tukamukai solver_demo` で 8×8 の例を解いて表示する。ソルバーの動作確認用 |
| `src/pick_place_node.cpp` | 司令塔と動作のノード | 解いて置く順番を決め、撮影姿勢でピースを見て覚え、つかんで置く（MoveIt）。手の位置・傾きの補正、経路の探し直し、止まった理由の記録もここ。`mode:=` で試験用の動きもできる |
| `src/place_order.cpp` | 置く順番 | 角から詰め、両側をふさがれたすき間に入れる回数が少ない順に並べる |
| `src/piece_assignment.cpp`・`src/grasp_yaw.cpp`・`src/tray_layout.cpp` | つかむピースと手の向き | 見つけたピースを解のどのピースにするか、人が置いたピースをマスに直す、手首が届く手の向き、置き場の割り当て |
| `src/piece_tf_node.py`・`src/piece_detect.py`・`src/piece_angle.cpp` | 認識 | 色（HSV）と形でピースの種類・位置・向きを求め、tf `piece_<種類>_<番号>` で出す |
| `src/case_dots.py`・`src/case_rim.py` | ケースの認識 | 黒い円の模様と枠の黒い 2 辺で、ケースの位置・向き・大きさ（4×4 / 8×8）を求め、tf `tukamukai_case` で出す |
| `src/camera_calib.py`・`src/camera_calib_math.py` | カメラの校正 | ケースの黒い円を見て、カメラの取り付け位置（mount_x・mount_y・mount_z）を求める |
| `src/demo_board.py`・`src/demo_view.py` | デモの画面 | 認識した画像、ソルバーの解、今何個目か、認識したピースの地図、止まった理由を 1 枚に並べる |
| `launch/main.launch.py` | デモの入口 | `board:=4x4 / 8x8 / auto` で、カメラ・認識・デモの画面・動作をまとめて起動する。launch ファイルは C++ のパッケージでも Python で書くのが ROS 2 の標準 |
| `config/` | 設定ファイル置き場 | 8×8 のピースの置き場（`tray_8x8.yaml`）、撮影姿勢、RViz の設定 |

**ハード**

| ファイル | 役割 | 詳細・いつ触るか |
|---|---|---|
| `perception/` | 認識の試作の置き場 | 堀さんが RealSense・OpenCV で試したコード・写真・メモを、途中のものも含めて置く。テストの書き方チェックの対象外。完成したら `src/` のノードにする（[perception/README.md](perception/README.md)） |
| `hardware/README.md` | ハードのデータの置き方 | フォルダの分け方、ファイル名の付け方、ブラウザから上げる手順 |
| `hardware/dimensions.md` | 設計値の一覧 | マスの大きさ・取っ手の寸法・色など。**ソフトの担当はここの値を使う**ので、値を変えたら知らせる |
| `hardware/handle/` など | 部品ごとのデータ | CAD の元データ、STEP、STL を部品ごとに置く |

**テスト**（`colcon test --packages-select tukamukai && colcon test-result --verbose` で実行）

| ファイル | 役割 | 詳細 |
|---|---|---|
| `test/test_board_geometry.cpp` | 座標の変換のテスト（gtest） | マスの中心の位置、回転角と yaw の符号、全種類・全部の向きでソルバーと同じマスに置かれるかを確かめる |
| `test/test_solver.cpp` | ソルバーのテスト（gtest） | 8×8 が埋まるか、解けない組み合わせを正しく判定するか、鏡像を使っていないかなどを確かめる |
| `test/test_place_order.cpp` ほか gtest | 動作まわりのテスト | 置く順番、手の向き、つかむピースの割り当て、置き場、平面の逆運動学、ピースの角度 |
| `test/test_*.py`（pytest） | 認識・画面のテスト | ピースの検出、ケースの円と枠、カメラの校正の計算、デモの画面 |
| （自動） | コードの書き方チェック | `package.xml` の `ament_lint_common` で、C++ の書式（uncrustify）、CMakeLists.txt、package.xml なども自動で検査される。C++ の書式は `ament_uncrustify --reformat <ファイル>` で自動で直せる |

## 進捗管理

進捗は [Issues](../../issues) と [Projects](../../projects) で管理します。
Milestone は3回の発表に対応しています。

| Milestone | 内容 | 日程 | リンク |
|-----------|------|------|--------|
| プラン発表 | 作るものの計画 | 2026年10月12日（月）第3週 | [発表資料](https://1drv.ms/p/c/defd3ac60481f035/IQDv-8OQs5LNSY_jyDj-PakUAZ9MSdc8Zf3vTxB-pTJmBM8?e=rSWqOR) |
| 中間発表 | デモ付き（4×4） | 2026年11月9日（月） | |
| 最終発表 | デモ付き（8×8） | 2026年12月21日（月） | |

## 開発ルール

- `main` には直接pushせず、作業ごとにブランチを切って Pull Request でマージする
  - GitHub のブラウザでファイルを編集・追加するときも同じです。「Commit changes」で **「Create a new branch for this commit and start a pull request」** を選んでください（「Commit directly to the main branch」は選ばない）
  - このリポジトリは非公開・無料プランのため、main への直接の書き込みを GitHub の設定で禁止できません。各自で気をつけてください
- ブランチ名は `feature/<内容>`（例：`feature/block-detection`）
- 作業を始めるときは対応する Issue に自分を Assign する
- 詰まったら Issue にコメントして早めに相談する

## ライセンス・謝辞

- 本リポジトリは [GNU General Public License v3.0](LICENSE)（GPL-3.0-or-later）で公開しています。後輩やほかのチームも、ライセンスに従って自由に使ってかまいません。改変したものを配るときは、ソースコードを公開し、同じライセンスにしてください
- Copyright (C) 2026 つかむ会（比屋根佳歩、石川奈々美、堀円香、キンジュンウ）
- 本リポジトリは以下を利用しています。
  - [rt-net/crane_x7_ros](https://github.com/rt-net/crane_x7_ros)：Apache License 2.0
  - [rt-net/crane_x7_description](https://github.com/rt-net/crane_x7_description)：RT社の独自ライセンス（[LICENSE](https://github.com/rt-net/crane_x7_description/blob/HEAD/LICENSE)）。研究開発目的での使用は許諾されていますが、商業目的での使用には RT社への問い合わせが必要です
- 参考にしたもの（コードはそのまま使わず、考え方を参考にした）
  - バナナ班の `color_sorting.cpp`（[ymgchi/crane_x7_ros](https://github.com/ymgchi/crane_x7_ros) の humble ブランチ、Apache License 2.0）：ピースの真上へ動いてから撮り直し、近くから見た位置と角度でつかむ（[docs/tests/2026-11-16_refine_grasp.md](docs/tests/2026-11-16_refine_grasp.md)）
  - `crane_x7_examples` の `color_detection`・`pick_and_place_tf`（rt-net/crane_x7_ros）：色でものを見つけて tf で出し、それを読んでつかむ流れ

© 2026 つかむ会（比屋根佳歩、石川奈々美、堀円香、キンジュンウ）
