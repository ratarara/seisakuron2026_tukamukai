# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

ロボット設計製作論実習3（2026年度 知能コース）、チーム「つかむ会」の開発リポジトリ `ratarara/seisakuron2026_tukamukai`。README・docs・コメントは日本語で書く。

## やりたいこと

テトリミノ型のピースを机の上にばらまき、CRANE-X7 が RealSense で認識してつかみ、ケースの枠にぴったり詰めるパズルを解く。

- ピースは**一段（2D）**のみ。積み上げはしない
- ピースの種類は**色と形**で認識する（テトリス標準色：I=水色、O=黄、T=紫、S=緑、Z=赤、J=青、L=オレンジ）。赤・オレンジ・黄は照明で混ざりやすいので、輪郭（マス数・形）で二重チェックする
- ケースは **8×8マス**（ピース16個分）。ピースは **O・J が3個、I・T・S・Z・L が2個**（2026-11-30 決定、#10）。一部を先に置いた状態から解くこともできる（`prefill_count`、`player_prefill`）
- **中間発表**：4×4 をピース4つ（I・S・L・L の3種類：水色・緑・オレンジ）で埋める。色相が離れていて認識しやすく、S・L は非対称なので回転の確認にもなる（2026-10-05 決定。2026-12-07 に実機で 4 個とも入った）
- **最終発表（2026-12-21）**：8×8。2026-12-19 に実機で 16 個とも置けた（1 回、約 8 分 10 秒）。結果と残っている課題は `docs/tests/README.md`

## 処理の流れ

1. **解く**：決まった個数のピースでケースを埋める配置と、置く順番を求める（ソルバー）
2. **ケースを見る**：ケースの黒い円の並びと枠の黒い 2 辺から、ケースの位置と向きを求める（`case_source:=fixed` なら引数の値を使う）
3. **一巡する**：左右の撮影姿勢を回り、見えたピースの種類・位置・向きを覚える
4. **1 個ずつ置く**：ピースの真上で撮り直して位置を直し、つかんで、ケースの指定の位置・向きに置く

ソフトの設計（ノード、やりとり、動く順番、最初の計画から変えたこと）は `docs/software_design.md`。要点：

- カメラ（RealSense D435 / D435i / D415）は **ハンドに付ける**。`main.launch.py`（中で `camera_d415.launch.py`）が起動するので、ロボット側の `demo.launch.py` に `use_d435` は付けない
- カメラの取り付け位置（`mount_x`・`mount_y`・`mount_z`）は機体とカメラで変わる。付け直したら `mode:=mount_check` で確かめる（`docs/real_robot_tips.md`）
- ノードは、認識 `piece_tf_node.py`（Python）と、司令塔・ソルバー・動作をまとめた `pick_place_node`（C++）。tf と標準の型のトピックでつなぐ（独自の型・サービス・アクションは使っていない）
- 位置は、カラー画像の位置とピースの高さから計算する。**深度画像と ArUco は使っていない**
- Gazebo と Mock ではカメラの画像は出ない

### ソルバーの制約

- 盤面を市松に塗ると T ピースは必ず 3:1 になるため、**T の個数が偶数でないと 8×8 は埋まらない**
- 行ごとの縞で塗ると J・L は向きに関係なく 3:1 になるため、**T を使わない場合は J+L の個数も偶数**でないと 8×8 は埋まらない
- S/Z、L/J は鏡像。裏返し動作はしない前提なので、**回転だけで解ける**ピースの組み合わせに限定する（ソルバーは鏡映を候補に入れない）
- 実装は `include/tukamukai/solver.hpp` と `src/solver.cpp`（ROS 非依存のライブラリ `tukamukai_solver`）。盤面を 64 ビットのマスクで表し、候補が最も少ないマスから埋めるバックトラッキングで、上の条件を探索中にも枝刈りに使う。8×8 のランダムな組み合わせで最悪 0.03 秒程度。`ros2 run tukamukai solver_demo` でデモ、テストは `test/test_solver.cpp`（gtest）

## ハードウェア

設計値は `hardware/dimensions.md`、8×8 のケースは `hardware/case/8x8_case.md`、取っ手は `hardware/handle_design.md`。

- **取っ手**：全ピースの上面に共通形状の取っ手（把持部 8 × 4 mm）をつけ、つかみ方を1種類に揃える。向きが決まるよう板状にする
- ハンドは**左右両方の指が動く**（`docs/notes/crane_x7_hand_measurement.md`）
- **位置決め（すり鉢と脚）**：ピースの裏の脚が、ケースの全マスのすり鉢状のくぼみに入り、置いたときに中心へ寄るようにした形（2026-12-14 の CAD。`hardware/dimensions.md` の「採用を見送る」は、その前のピースの記録）。どこまでずれを戻せるかは測っていない
- ピースの外形は、マスより片側 0.5 mm くらい小さい
- ケースのマスには、位置を認識するための黒い円を 1 マスおきに塗ってある
- ロボットはケースの底に押し付けず、少し上でハンドを開いて離す（`fill_release_dz`）

## 動作環境

- Ubuntu 24.04 LTS / ROS 2 Jazzy
- `~/ros2_ws/src/` に本リポジトリと `rt-net/crane_x7_ros`、`rt-net/crane_x7_description`（`-b $ROS_DISTRO`）を並べて置く
- Intel RealSense（`ros-jazzy-realsense2-camera`。`package.xml` の依存に `realsense2_camera` を入れる）
- アームは `crane_x7_examples` の `demo.launch.py`（MoveIt ベース）で別に起動し、本パッケージのノードから指令する

## パッケージ構成

`ament_cmake` パッケージ `tukamukai`。**言語は、動作・ソルバーが C++17（rclcpp）、認識・校正・デモの画面が Python**。C++ はチームメンバーが慣れていて、MoveIt・crane_x7_examples も C++ のため。README の「ディレクトリ構成」に従い、新しい構成を発明しない。各ファイルの役割は `docs/files.md`。

- `package.xml`, `CMakeLists.txt`
- 新しいノードは `CMakeLists.txt` に `add_executable` を追加し、`install(TARGETS ... DESTINATION lib/${PROJECT_NAME})` に足す。ROS に依存しない処理はライブラリに分けて gtest でテストする
- `include/tukamukai/`：ヘッダ、`src/`：実装と各ノードの main
- `test/`：gtest。lint は ament_lint_common（uncrustify・lint_cmake・xmllint など）。コードの書式は `ament_uncrustify --reformat <ファイル>` で自動で直せる
- `launch/` のファイルは C++ パッケージでも Python で書く（ROS 2 の標準）
- `launch/`：エントリポイントは `main.launch.py`
- `perception/`：認識（B・堀さん）の試作コード・写真・メモの置き場。`colcon test` の lint 対象外（CMakeLists.txt の AMENT_LINT_AUTO_FILE_EXCLUDE、pep257 は launch/・test/ のみ）。完成したら `src/` のノードにする
- `config/`：カメラ・パラメータ設定
- `docs/`：発表資料・議事録・環境構築手順

## コマンド

```bash
# ビルド（ワークスペースのルートで）
cd ~/ros2_ws
rosdep install -r -y -i --from-paths src
colcon build --symlink-install --packages-select tukamukai
source install/setup.bash

# 実機を起動し、別ターミナルでデモを起動（4x4・8x8・auto を必ず指定。auto はケースを見て決める。カメラの型は自動で見分ける）
ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0
ros2 launch tukamukai main.launch.py board:=8x8

# ソルバーのデモ
ros2 run tukamukai solver_demo

# テスト（gtest と lint）
colcon test --packages-select tukamukai && colcon test-result --verbose
```

## 開発ルール

- ライセンスは **GPL-3.0-or-later**（`LICENSE`、2026-11-16 に Apache-2.0 から変更）。著作権者は「2026 つかむ会（比屋根佳歩、石川奈々美、堀円香、キジュンウ）」
- PR と main への push のたびに、GitHub Actions（`.github/workflows/build_and_test.yml`）が `ros:jazzy-ros-base` の上でビルドと `colcon test` を行う。crane_x7_* と realsense2_camera は rosdep で入らない・起動にしか使わないので飛ばしている。ビルドに新しい依存を足すときは、rosdep で入るか確かめる
- `main` に直接 push しない。作業ごとに `feature/<内容>` ブランチを切って PR でマージ
- PR の説明に `Closes #<Issue番号>` を書いて Issue と紐づける
- Issue は1回の講義で終わるサイズに切る。ラベル：認識／ソルバー／動作計画／ハード／調査／バグ
- 進捗管理（`docs/development.md`）：スケジュール（ガントチャート）は Backlog、個別タスクと記録は GitHub Issues/Projects
- Milestone はプラン発表（第3回、2026-10-12）・中間発表・最終発表に対応
- 講義時間内で終わる計画にする（見積もりの3倍かかる前提）

## リポジトリに残すもの

- コード（途中でも Draft PR で小さく共有）
- `docs/notes/`：調査メモ
- `docs/troubleshooting.md`：つまずいたことと解決方法
- `docs/minutes/YYYY-MM-DD.md`：議事録と決定事項（判断の理由も）
- `hardware/`：ピース・ケースの CAD（STEP など）と STL、設計値
- 実験記録（条件と結果を表で）
- 入れないもの：`build/` `install/` `log/`（.gitignore）、動画や rosbag などの大きいファイル（Drive に置いてリンク）

## 残っている TODO

- 残っている課題（ケースの位置のずれなど）：`docs/tests/README.md`
- 遠いピースをつかむと手が傾く（#80）、繰り返し試験（#37）
- `hardware/dimensions.md` が古い。ケースの寸法・ピースの外形・脚とすり鉢を、2026-12-14 の CAD に合わせる
- 著作権表示のチェック（ament_copyright）はスキップ中。全ファイルの先頭に GPL-3.0 の著作権表示を入れたら、CMakeLists.txt のスキップを外す
