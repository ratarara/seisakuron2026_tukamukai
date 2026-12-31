# 各ファイルの説明

## ディレクトリ構成

```
seisakuron2026_tukamukai/
├── README.md              # リポジトリの説明書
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
│   ├── development.md     # 進捗管理・開発ルール
│   ├── files.md           # このファイル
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

## ファイルごとの役割

**ドキュメント**

| ファイル | 役割 | 詳細・いつ触るか |
|---|---|---|
| `README.md` | リポジトリの説明書 | 概要・セットアップ・使い方・ルールをまとめたもの。GitHub のトップに表示される。手順や構成が変わったら更新する |
| `CLAUDE.md` | Claude Code 向けのメモ | やりたいこと、処理の流れ、ソルバーの制約、ハードの案、開発ルール、TODO。Claude Code が作業前に読む。方針が決まったら更新する |
| `LICENSE` | ライセンスの本文 | GNU General Public License v3.0。誰でも使う・改変する・配ることができる。ただし、改変したものを配るときは、ソースコードも公開し、同じ GPL-3.0 にする必要がある |
| `docs/ros2_setup.md` | ROS 2 環境構築手順 | 何も入っていない Ubuntu 24.04 に ROS 2 Jazzy の開発環境を作る手順。新しいメンバーや PC の再インストール時に使う |
| `docs/recognition_without_camera.md` | カメラなしで認識を作る手順 | RealSense で rosbag を記録し、その記録と写真で HSV のしきい値・輪郭・ロボットの座標への変換を作る。カメラを使える時間が限られているときに使う |
| `docs/real_robot.md` | 実機の動かし方 | 実機の起動、4×4・8×8 のデモの手順と引数、ケースの見つけ方、カメラの校正、速さの設定、止まったときの直し方 |
| `docs/software_design.md` | ソフトの設計 | 今のノードの分け方、ノード間のやりとり、動く順番、最初の計画から変えたこと |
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
| `perception/` | 認識の試作の置き場 | 堀さんが RealSense・OpenCV で試したコード・写真・メモを、途中のものも含めて置く。テストの書き方チェックの対象外。完成したら `src/` のノードにする（[perception/README.md](../perception/README.md)） |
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
