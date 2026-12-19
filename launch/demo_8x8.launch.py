# 最終発表のデモ：カメラでケースとピースを見つけ、8×8 のケースに敷き詰める
#
#   ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0
#   ros2 launch tukamukai camera_d415.launch.py camera:=d435      # カメラ（mount_* は校正した値）
#   ros2 launch tukamukai demo_8x8.launch.py
#
# demo_4x4.launch.py（認識のノード・デモの画面・fill_4x4）を、8×8 用の値で起動するだけのファイル。
# どの値も、起動するときに demo_4x4.launch.py と同じ名前で変えられる（例：carry_speed:=0.04）。
#
# 8×8 用の値（2026-12-14、docs/real_robot.md）：
#   - 16 個ともロボットが置く（2026-12-14。最初に 6 か所を一巡して全部覚えるようになり、見える範囲が
#     広がったので、人が先に置く分はなしにした。前の 4 個を先に置くやり方は prefill_count:=4）。
#     ピースはケースの左右に置く
#   - 撮影姿勢 A（左）・A2（右）と撮り直し：石川さんの計算（docs/fill_8x8_layout.md）。
#     置き場 config/tray_8x8.yaml の 16 か所が、A か A2 に 1 cm 以上の余裕で写る
#   - 撮影姿勢 B：カメラの真下が 8×8 のケースの中心に来る位置（12/7 の取り付け位置で計算）
#   - ケースは始めにカメラで見つける（case_source:=camera、黒い円と枠の黒い 2 辺）
#   - ケースの目安の位置・肘の制限・補正の設定は、石川さんの 8×8 の起動（docs/fill_8x8_layout.md）と同じ
# 撮影姿勢の値は 12/7 のカメラの取り付け位置（mount 0.0155, 0.0114, 0.032）で計算したもの。
# 実機では確認用の画像を見て合わせる。

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# 名前 -> (8×8 用の値, 説明)。demo_4x4.launch.py の同じ名前の引数に渡す
DEFAULTS = {
    'case_cells': ('8', 'cells per side of the case'),
    'case_mark_z': ('0.007', 'height [m] of the black dots (on the slope of the cones)'),
    'case_source': ('camera', 'find the case with the camera first (fixed = case_x / case_y)'),
    'case_x': ('0.136', 'x [m] of the outside corner of the case (the black corner)'),
    'case_y': ('-0.084', 'y [m] of the outside corner of the case'),
    'case_wall': ('0.004', 'inset [m] from the outside corner to cell (0, 0)'),
    'prefill_count': ('0', 'pieces put in the case by hand first (nearest to the base)'),
    # 同じ種類が複数見えたら、この割り当ての置き場に近いものを選ぶ（左右をまたいで運ばない。#115）
    'tray_file': (
        os.path.join(get_package_share_directory('tukamukai'), 'config', 'tray_8x8.yaml'),
        'YAML of the waiting spots (camera: pick the piece near its assigned spot)',
    ),
    # 撮影姿勢 A・A2 と撮り直し：石川さんの計算（docs/fill_8x8_layout.md、12/7 の取り付け位置）
    'observe_x': ('0.189', 'hand x [m] at pose A (pieces on the left)'),
    'observe_y': ('0.190', 'hand y [m] at pose A'),
    'observe_z': ('0.33', 'hand height [m] at pose A'),
    'observe2': ('true', 'look at pose A2 (pieces on the right) if not found at pose A'),
    'observe2_x': ('0.189', 'hand x [m] at pose A2'),
    'observe2_y': ('-0.190', 'hand y [m] at pose A2'),
    'observe2_z': ('0.33', 'hand height [m] at pose A2'),
    # 最初に、左の真横から右の真横まで 6 か所を一巡して、つかめる範囲（土台から 130〜300 mm）の
    # ピースを全部覚える。そのあとは覚えたピースに直行する。腕が横へ振れるので、まわりに物や人がない
    # ようにする（後ろは机がないので見ない）
    'survey': ('true', 'first look around (left side to right side) and remember every piece'),
    'refine_max_iter': ('1', 'look again from above the piece this many times'),
    'refine_max_shift': ('0.03', 'maximum distance [m] to match a piece during refinement'),
    'refine_hand_yaw': ('observe', 'look again with the same hand yaw as pose A'),
    'refine_stop_on_fail': ('false', 'if not seen from above, grasp at the observed position'),
    'refine_z': ('0.246', 'hand height [m] when looking again from above'),
    # 撮影姿勢 B：12/7 の取り付け位置で、カメラの真下が 8×8 のケースの中心 (0.22, 0.00) に来る位置
    'show_x': ('0.244', 'hand x [m] at pose B (the whole 8x8 case in view)'),
    'show_y': ('0.033', 'hand y [m] at pose B'),
    'show_z': ('0.32', 'hand height [m] at pose B'),
    'down_elbow_min_deg': ('-150.0', 'elbow limit [deg] (reach the pieces near the base)'),
    'comp_max_iter': ('4', 'max number of correction moves'),
    'comp_stop_on_fail': ('false', 'keep going if the correction does not settle'),
    # 時間を縮める（2026-12-19、ブランチ feature/faster-8x8 で実機で確かめる）：
    # 持ち上げる・横に運ぶ・離れるを 0.02 → 0.05 m/s に。下ろすときも、目標の 2 cm 上までは
    # この速さで、最後の 2 cm だけ lift_speed（0.02 m/s）でゆっくり下ろす
    'carry_speed': ('0.05', 'straight-line speed away from the piece [m/s] (lift, carry, away)'),
    'slow_dz': ('0.02', 'going down: fast until this high [m] above the target, then slow'),
    # ピースを持っていないとき（撮影姿勢・撮り直し・つかむ場所の真上へ、つかむ前に下ろす前半、
    # 離したあと）はもっと速く。持っているときは speed_scale 0.3・carry_speed 0.05 のまま
    'empty_speed': ('0.08', 'straight-line speed [m/s] without a piece'),
    # 置く向きへの手首の回転を、横に運びながら行う（運んでから回すのより約 2 秒速い）
    'carry_turn_speed_deg': ('45.0', 'turn the wrist while carrying at this speed [deg/s]'),
    'empty_speed_scale': ('0.5', 'joint speed scale without a piece (holding: speed_scale)'),
}


def generate_launch_description():
    args = [DeclareLaunchArgument(name, default_value=default, description=description)
            for name, (default, description) in DEFAULTS.items()]
    demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('tukamukai'), 'launch', 'demo_4x4.launch.py')
        ),
        launch_arguments={name: LaunchConfiguration(name) for name in DEFAULTS}.items(),
    )
    return LaunchDescription(args + [demo])
