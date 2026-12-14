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
#   - 16 個のうち、土台に近い 4 個（I・I・J・O）は人が先にケースに置き、ロボットは 12 個を置く
#     （prefill_count、#114）。ピースは 1 つの撮影姿勢に収まらないので、ケースの左右に置く
#   - 撮影姿勢 A（左）・A2（右）：手首を 180° にして、画像の長い辺をロボットの前後に合わせる
#     （石川さんの置き場 config/tray_8x8.yaml の片側 8 か所が 1 枚に写る計算。余裕は約 1 cm）
#   - 撮影姿勢 B：8×8 のケース全体が写る位置（docs/notes/2026-12-07_8x8_case_view.md）
#   - ケースは始めにカメラで見つける（case_source:=camera、黒い円と枠の黒い 2 辺）
#   - ケースの目安の位置・肘の制限・補正の設定は、石川さんの 8×8 の起動（docs/fill_8x8_layout.md）と同じ
# 撮影姿勢の値は、カメラの公式の取り付け位置で計算したもの。実機では確認用の画像を見て合わせる。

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
    'prefill_count': ('4', 'pieces put in the case by hand first (nearest to the base)'),
    'observe_x': ('0.20', 'hand x [m] at pose A (pieces on the left)'),
    'observe_y': ('0.12', 'hand y [m] at pose A'),
    'observe_z': ('0.32', 'hand height [m] at pose A'),
    'observe_yaw': ('180.0', 'hand yaw [deg] at pose A (long side of the image along x)'),
    'observe2': ('true', 'look at pose A2 (pieces on the right) if not found at pose A'),
    'observe2_x': ('0.20', 'hand x [m] at pose A2'),
    'observe2_y': ('-0.21', 'hand y [m] at pose A2'),
    'observe2_z': ('0.32', 'hand height [m] at pose A2'),
    'observe2_yaw': ('180.0', 'hand yaw [deg] at pose A2'),
    'show_x': ('0.26', 'hand x [m] at pose B (the whole 8x8 case in view)'),
    'show_y': ('0.032', 'hand y [m] at pose B'),
    'show_z': ('0.32', 'hand height [m] at pose B'),
    'down_elbow_min_deg': ('-150.0', 'elbow limit [deg] (reach the pieces near the base)'),
    'comp_max_iter': ('4', 'max number of correction moves'),
    'comp_stop_on_fail': ('false', 'keep going if the correction does not settle'),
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
