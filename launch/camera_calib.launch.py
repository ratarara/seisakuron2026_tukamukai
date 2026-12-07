# カメラの取り付け位置（mount_x・mount_y・mount_z）を、ケースの黒い円の模様で校正する
#
#   ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0
#   ros2 launch tukamukai camera_d415.launch.py camera:=d435        # 今の mount_* のまま
#   ros2 launch tukamukai camera_calib.launch.py calib_x:=0.26 calib_y:=0.0
#
# ケース（空にしておく）の中心を、手の真下（calib_x, calib_y）あたりに置く。腕が真上で手の向きを
# -90°・0°・90°・180° と変えて止まり、camera_calib.py が取り付け位置のずれを計算して
#   [calib] now mount_x ... -> try: mount_x:=... mount_y:=... mount_z:=...
# と表示する。その値をカメラの launch に渡して起動し直し、もう一度このファイルで確かめる
# （ずれが 1〜2 mm 以下になれば終わり）。使い方は docs/real_robot.md の「カメラの取り付け位置の校正」

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGS = {
    'calib_x': ('0.26', 'hand x [m] above the case center'),
    'calib_y': ('0.0', 'hand y [m] above the case center'),
    'calib_z': ('0.30', 'hand height [m]'),
    'calib_yaws_deg': ('-90,0,90,180', 'hand yaws [deg] to stop at'),
    'calib_hold_sec': ('5.0', 'stay at each yaw [s]'),
    'speed_scale': ('0.3', 'speed scale 0.0-1.0'),
    'case_cells': ('4', 'cells per side of the case (4 or 8)'),
    'case_mark_z': ('0.010', 'height [m] of the black dots in the case (from base_link)'),
    'image_topic': ('/camera/color/image_raw', 'color image topic'),
    'view': ('true', 'true: show the recognition image'),
}


def generate_launch_description():
    args = [DeclareLaunchArgument(name, default_value=default, description=description)
            for name, (default, description) in ARGS.items()]

    recognizer = Node(
        package='tukamukai',
        executable='piece_tf_node.py',
        name='piece_tf_node',
        output='screen',
        parameters=[{
            'image_topic': LaunchConfiguration('image_topic'),
            'case_cells': ParameterValue(LaunchConfiguration('case_cells'), value_type=int),
            'case_mark_z': ParameterValue(LaunchConfiguration('case_mark_z'), value_type=float),
        }],
    )
    calib = Node(
        package='tukamukai',
        executable='camera_calib.py',
        name='camera_calib',
        output='screen',
    )
    viewer = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        arguments=['/piece_tf_node/image'],
        condition=IfCondition(LaunchConfiguration('view')),
    )
    arm = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('tukamukai'), 'launch', 'pick_place.launch.py')
        ),
        launch_arguments={
            'mode': 'camera_calib',
            **{name: LaunchConfiguration(name) for name in (
                'calib_x', 'calib_y', 'calib_z', 'calib_yaws_deg', 'calib_hold_sec',
                'speed_scale')},
        }.items(),
    )
    # 認識のノードが起動してから動き始める
    return LaunchDescription(
        args + [recognizer, calib, viewer, TimerAction(period=3.0, actions=[arm])])
