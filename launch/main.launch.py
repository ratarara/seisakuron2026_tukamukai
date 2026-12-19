# つかむ会のデモの入口：カメラと、4×4 か 8×8 のデモをまとめて起動する
#
#   ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0   # 先にロボット（use_d435 は付けない）
#   ros2 launch tukamukai main.launch.py board:=4x4                        # 中間発表の 4×4
#   ros2 launch tukamukai main.launch.py board:=8x8                        # 最終発表の 8×8
#   ros2 launch tukamukai main.launch.py board:=auto                       # ケースを見て決める
#
# - board（4x4 / 8x8 / auto）は必ず指定する（付けないと止まる）
# - board:=auto：始めに撮影姿勢 B でケースを見て、黒い円の並びから 4×4 か 8×8 かを決める。
#   8×8 のデモの設定（置き場を全部探す撮影姿勢など）のまま、4×4 なら先に置くピースはなし
# - カメラ（camera_d415.launch.py）：付いている RealSense の型（D415 / D435）を USB から見分け、
#   取り付け位置の初期値もその型の値にする（camera:=d415 / d435、mount_x:=... で変えられる）
# - デモ：board:=4x4 なら demo_4x4.launch.py、8x8 なら demo_8x8.launch.py。どちらもデモの画面が自動で開く。
#   デモの引数は、そのまま付けて渡せる（例：board:=8x8 carry_speed:=0.04）
# - カメラの画像が出るまで少し待ってから、デモを始める

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# board -> (起動ファイル, 渡す引数)
BOARDS = {
    '4x4': ('demo_4x4.launch.py', {}),
    '8x8': ('demo_8x8.launch.py', {}),
    'auto': ('demo_8x8.launch.py', {'case_cells': '0'}),
}


def launch_file(name):
    return PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('tukamukai'), 'launch', name))


def choose(context):
    board = LaunchConfiguration('board').perform(context)
    if board not in BOARDS:
        raise RuntimeError(f"board must be 4x4, 8x8 or auto (got '{board}'). "
                           'Example: ros2 launch tukamukai main.launch.py board:=8x8')
    actions = [LogInfo(msg=f'[main] {board} demo')]
    if LaunchConfiguration('camera_launch').perform(context) == 'true':
        actions.append(IncludeLaunchDescription(
            launch_file('camera_d415.launch.py'),
            launch_arguments={'camera': LaunchConfiguration('camera')}.items()))
    actions.append(TimerAction(
        period=float(LaunchConfiguration('start_delay_sec').perform(context)),
        actions=[IncludeLaunchDescription(
            launch_file(BOARDS[board][0]),
            launch_arguments={
                **BOARDS[board][1],
                'refine_max_shift': LaunchConfiguration('refine_max_shift'),
            }.items())]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        # 既定値なし：4x4・8x8・auto のどれかを必ず指定してもらう
        DeclareLaunchArgument(
            'board', description='which demo: 4x4, 8x8 or auto (look at the case; required)'),
        DeclareLaunchArgument(
            'camera', default_value='auto',
            description='camera model: auto (look at the USB devices), d415 or d435'),
        DeclareLaunchArgument(
            'camera_launch', default_value='true',
            description='false: the camera is started separately'),
        DeclareLaunchArgument(
            'start_delay_sec', default_value='5.0',
            description='wait this long [s] for the camera before starting the demo'),
        DeclareLaunchArgument(
            'refine_max_shift', default_value='0.03',
            description='maximum distance [m] to match a piece during refinement'),
        OpaqueFunction(function=choose),
    ])
