# ハンドに RealSense D415 を付けたときに、カメラを起動し、カメラの位置を tf で出す
#
#   ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0      # use_d435 は付けない
#   ros2 launch tukamukai camera_d415.launch.py                 # 付いているカメラの型を自動で見分ける
#   ros2 launch tukamukai camera_d415.launch.py camera:=d435    # 型を指定する
#   ros2 launch tukamukai demo_4x4.launch.py
#
# なぜ：demo.launch.py の use_d435:=true は、カメラのドライバーに device_type: d435 を渡すので、
# D415 では起動しない。ロボットのモデル（URDF）のカメラの位置も D435 の寸法で計算している。
# そこで use_d435 なしで起動し、カメラとその位置はここで出す。
#
# カメラの位置：
#   1. crane_x7_gripper_base_link → camera_bottom_screw_frame（カメラの底のねじ穴）
#      crane_x7_description の use_d435 と同じ値。D415 も同じマウンタに、底のねじで付けている前提
#   2. camera_bottom_screw_frame → camera_link
#      realsense2_description の _d415.urdf.xacro の値（D435 とは前に約 10 mm、横に 2.5 mm 違う）
#   camera_link から先（color の光軸など）は、カメラのドライバーが本体の校正値で出す
#
# 取り付け方が違うときは、mount_* の引数で 1 の値を変える。決め方は docs/real_robot.md

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# mount_* はマウンタのねじ位置。同じマウンタの底ねじなので両モデル共通。
# 名前 -> (既定値, 説明)。もとは crane_x7_description（use_d435）と同じ (0, 0.032, 0.0191)。
# 2026-11-16 に、定規で測った 4 ピースの位置と、撮影姿勢 A で認識した位置を比べ、
# 認識が平均 (-50.5, -53.3) mm ずれていたので直し、もう一度測って残り (+5, +5) mm も直した
# 2026-12-07 に、撮影姿勢 A（手の向き -90°）で認識したピースの座標に爪を下ろし、
# 取っ手の真上に来るまで合わせた値（docs/tests/2026-12-07_camera_4x4.md）。
# それまでの 11/16 の値 (-0.048, -0.014, 0.0191) は定規の基準が約 7 cm ずれていた
# 2026-12-14：カメラの型（と機体）が変わると値が変わった（D415 で合わせ直すと (-0.002, 0.044, 0.032)。
# docs/tests/2026-12-14_real_8x8_camera.md）。そこで型ごとに初期値を持ち、付いているカメラの型で選ぶ
# （mount_x などを指定したら、そちらを使う）
MOUNT_BY_CAMERA = {
    'd435': ('0.0155', '0.0114', '0.032'),   # 2026-12-07、D435
    'd415': ('-0.002', '0.044', '0.032'),    # 2026-12-14、D415
}
MOUNT_ARGS = {
    'mount_x': ('auto', 'x [m] of the camera bottom screw in crane_x7_gripper_base_link '
                '(auto = the value for the camera model)'),
    'mount_y': ('auto', 'y [m] of the camera bottom screw (auto = for the camera model)'),
    'mount_z': ('auto', 'z [m] of the camera bottom screw (auto = for the camera model)'),
    'mount_roll': (str(math.radians(-90)), 'roll [rad] of the camera'),
    'mount_pitch': (str(math.radians(-90)), 'pitch [rad] of the camera'),
    'mount_yaw': ('0.0', 'yaw [rad] of the camera'),
}

# USB の製品番号（Intel 8086）→ カメラの型
USB_PRODUCTS = {'0ad3': 'd415', '0b07': 'd435', '0b3a': 'd435'}   # 0b3a は D435i


def detect_camera():
    """USB に付いている RealSense の型（d415 / d435）. 見つからなければ None."""
    root = '/sys/bus/usb/devices'
    try:
        names = os.listdir(root)
    except OSError:
        return None
    for name in sorted(names):
        try:
            with open(os.path.join(root, name, 'idVendor')) as f:
                vendor = f.read().strip()
            with open(os.path.join(root, name, 'idProduct')) as f:
                product = f.read().strip()
        except OSError:
            continue
        if vendor == '8086' and product in USB_PRODUCTS:
            return USB_PRODUCTS[product]
    return None


# realsense2_description/urdf/_d415.urdf.xacro と _d435.urdf.xacro の値：ねじ穴 → camera_link
SCREW_TO_LINK = {
    'd415': ('0.0', '0.020', '0.0115'),
    'd435': ('0.0106', '0.0175', '0.0125'),
}


def generate_launch_description():
    args = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, (default, description) in MOUNT_ARGS.items()
    ]
    args.append(DeclareLaunchArgument(
        'camera', default_value='auto',
        description='camera model on the hand: auto (look at the USB devices), d415 or d435',
    ))

    def launch_for_camera(context):
        camera = LaunchConfiguration('camera').perform(context)
        if camera == 'auto':
            camera = detect_camera()
            if camera is None:
                raise RuntimeError(
                    'No RealSense D415 / D435 found on USB. Is the camera plugged in? '
                    '(or give camera:=d415 / camera:=d435)')
        if camera not in SCREW_TO_LINK:
            raise RuntimeError(
                f"Invalid camera '{camera}'. Allowed values are: auto, d415, d435."
            )
        # 取り付け位置：auto ならカメラの型の値、指定されていればその値
        mount = [LaunchConfiguration(f'mount_{a}').perform(context) for a in 'xyz']
        mount = [MOUNT_BY_CAMERA[camera][i] if v == 'auto' else v for i, v in enumerate(mount)]
        mount_tf = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_mount_tf',
            arguments=[
                '--x', mount[0],
                '--y', mount[1],
                '--z', mount[2],
                '--roll', LaunchConfiguration('mount_roll'),
                '--pitch', LaunchConfiguration('mount_pitch'),
                '--yaw', LaunchConfiguration('mount_yaw'),
                '--frame-id', 'crane_x7_gripper_base_link',
                '--child-frame-id', 'camera_bottom_screw_frame',
            ],
        )
        info = LogInfo(msg=f'[camera] {camera.upper()}  mount (x, y, z) = ({mount[0]}, '
                           f'{mount[1]}, {mount[2]}) m')

        screw_to_link = SCREW_TO_LINK[camera]
        screw_to_link_tf = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_screw_to_link_tf',
            arguments=[
                '--x', screw_to_link[0],
                '--y', screw_to_link[1],
                '--z', screw_to_link[2],
                '--frame-id', 'camera_bottom_screw_frame',
                '--child-frame-id', 'camera_link',
            ],
        )

        realsense = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [get_package_share_directory('realsense2_camera'), '/launch/rs_launch.py']
            ),
            launch_arguments={
                'camera_namespace': '',
                'device_type': camera,
                'enable_depth': 'false',
                'enable_infra1': 'false',
                'enable_infra2': 'false',
                'pointcloud.enable': 'false',
                'align_depth.enable': 'false',
                'rgb_camera.color_profile': '640,480,15',
            }.items(),
        )
        return [info, mount_tf, screw_to_link_tf, realsense]

    # 認識（piece_tf_node.py）はカラー画像だけを使う（深度は使わない）。
    # 2026-11-16 にカラー 1280×720 と深度を出していたら PC が固まったので（原因は未確定）、
    # 深度を切り、カラーも 640×480・15 fps にして、USB と PC の負荷を下げる。
    # 撮影姿勢 A（config/observation_pose.yaml）は 640×480 の画角（横 約 55°）で決めてある。
    # D415 は 848×480・15 fps のカラーを受け付けず、640×480 になった（2026-11-16）
    return LaunchDescription(args + [OpaqueFunction(function=launch_for_camera)])
