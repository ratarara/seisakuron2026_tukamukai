# つかむ会（seisakuron2026_tukamukai）

[![build and test](https://github.com/ratarara/seisakuron2026_tukamukai/actions/workflows/build_and_test.yml/badge.svg)](https://github.com/ratarara/seisakuron2026_tukamukai/actions/workflows/build_and_test.yml)

千葉工業大学 未来ロボティクス学科「ロボット設計製作論実習3（2026年度 知能コース）」のチーム「つかむ会」のリポジトリです。

## 概要

CRANE-X7 と RealSense を使って、机の上にばらまいたテトリミノ型のピースを認識・把持し、8×8マスのケースにぴったり詰めるパズルを解くロボットを作ります。

1. カメラのキャリブレーションと、マーカーによるケース座標系の推定
2. 色（HSV）と輪郭でピースの種類と位置・向きを認識
3. ソルバーで枠を埋める配置を探索
4. CRANE-X7 でピースを順につかみ、指定の位置・向きに置く

- デモ動画：（最終発表後に追加）
- 発表資料：[docs/](docs/)

## メンバー

| 名前 | GitHub | 担当 |
|------|--------|------|
| 比屋根佳歩 | [@ratarara](https://github.com/ratarara) | D：司令塔・統合（ソルバー、ノード間のデータ形式、全体をつなぐ） |
| 石川奈々美 | [@73lkj](https://github.com/73lkj) | C：動作（MoveIt でつかんで置く、撮影姿勢への移動） |
| 堀円香 | [@s25c1099](https://github.com/s25c1099) | B：認識（RealSense と OpenCV でピースとケースの位置を求める） |
| キンジュンウ | [@s25c1032xl-cpu](https://github.com/s25c1032xl-cpu) | A：ハード＋ソフトウェアの動作確認（取っ手・ピース・ケースの設計と印刷、カメラのマウンタ、各プログラムのテストと記録） |

担当ごとに作るものは [docs/software_design.md](docs/software_design.md) を見てください。

第3週発表スライド
https://1drv.ms/p/c/defd3ac60481f035/IQDv-8OQs5LNSY_jyDj-PakUAZ9MSdc8Zf3vTxB-pTJmBM8?e=rSWqOR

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

実機をつなぐときは、先に USB の設定が必要です（→ [docs/real_robot.md](docs/real_robot.md)）。

```bash
# 実機の起動
ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0

# 別ターミナルで本パッケージを起動
ros2 launch tukamukai main.launch.py

# ソルバーだけ試す（ロボット・カメラ不要）
ros2 run tukamukai solver_demo

# ソルバーの解を RViz で立体のアニメーションにする（ロボット・カメラ不要。docs/simulation.md）
ros2 launch tukamukai solver_viz.launch.py              # 4×4
ros2 launch tukamukai solver_viz.launch.py preset:=8x8  # 8×8
```

<!-- launchファイル名・引数は実装に合わせて書き換える -->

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
├── include/
│   └── tukamukai/
│       ├── solver.hpp     # ソルバーのヘッダ（使い方の説明つき）
│       └── board_geometry.hpp  # マス → ケース座標 → ロボット座標の変換
├── src/
│   ├── solver.cpp         # ソルバーの実装
│   ├── solver_demo.cpp    # ソルバーのデモ
│   ├── board_geometry.cpp # 座標の変換の実装
│   └── solver_viz.cpp     # ソルバーの解を RViz に表示するノード
├── launch/
│   ├── main.launch.py     # 全体の起動ファイル
│   └── solver_viz.launch.py  # ソルバーの解の表示
├── config/
│   ├── solver_viz.rviz    # ソルバーの解を表示する RViz の設定（4×4）
│   └── solver_viz_8x8.rviz  # 同じ（8×8。カメラを引いたもの）
├── test/
│   ├── test_solver.cpp    # ソルバーのテスト
│   └── test_board_geometry.cpp  # 座標の変換のテスト
├── docs/
│   └── ros2_setup.md      # ROS 2 環境構築の手順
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
| `launch/main.launch.py` | 全体の起動ファイル | `ros2 launch tukamukai main.launch.py` で使う。認識・ソルバー・動作計画のノードができたらここに追加する（今は空）。launch ファイルは C++ のパッケージでも Python で書くのが ROS 2 の標準 |
| `config/` | 設定ファイル置き場 | カメラのパラメータや HSV のしきい値などを YAML で置く予定。`.gitkeep` は空のフォルダを Git に残すための空ファイル |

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
| （自動） | コードの書き方チェック | `package.xml` の `ament_lint_common` で、C++ の書式（uncrustify）、CMakeLists.txt、package.xml なども自動で検査される。C++ の書式は `ament_uncrustify --reformat <ファイル>` で自動で直せる |

### 今後追加する予定のもの

| 場所 | 中身 |
|---|---|
| `docs/notes/` | 調査メモ |
| `docs/minutes/YYYY-MM-DD.md` | 議事録と決定事項（判断の理由も） |
| `docs/troubleshooting.md` | つまずいたことと解決方法 |

## 進捗管理

進捗は [Issues](../../issues) と [Projects](../../projects) で管理します。
Milestone は3回の発表に対応しています。

| Milestone | 内容 | 日程 | リンク |
|-----------|------|------|--------|
| プラン発表 | 作るものの計画 | 2026年10月12日（月）第3週 | [発表資料](https://1drv.ms/p/c/defd3ac60481f035/IQDv-8OQs5LNSY_jyDj-PakUAZ9MSdc8Zf3vTxB-pTJmBM8?e=rSWqOR) |
| 中間発表 | デモ付き | 2026年11月9日（月） | |
| 最終発表 | デモ付き | 2026年12月21日（月） | |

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
- 以下を参考にしました。
  - [ymgchi/crane_x7_ros](https://github.com/ymgchi/crane_x7_ros)（バナナ班、humble ブランチの `color_sorting.cpp`）：Apache License 2.0。ピースの真上へ動いてから撮り直し、その位置でつかむという考え方を参考にしました（コードは使っていません。[記録](docs/tests/2026-11-16_refine_grasp.md)）
- ほかにコードを参考・流用した場合は、ここに元リポジトリとライセンスを記載する。

© 2026 つかむ会（比屋根佳歩、石川奈々美、堀円香、キンジュンウ）
