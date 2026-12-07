#!/usr/bin/env python3
# カメラの取り付け位置（mount_x・mount_y・mount_z）を、ケースの黒い円の模様で校正するノード
#
#   ros2 launch tukamukai camera_calib.launch.py      # 認識のノード・このノード・腕の動きをまとめて起動
#
# 認識のノード（piece_tf_node.py）が出す ~/case（ケースを測った値）を集め、手の向きごとにまとめる。
# 手の向きが 2 通り以上そろったら、取り付け位置のずれを計算して表示する（計算は camera_calib_math.py）。
# 終わったら（Ctrl + C でも）、カメラの launch に渡す mount_x・mount_y・mount_z を表示する。

import json
import math

from camera_calib_math import corrected_center, hand_yaw, quat_to_matrix, solve_mount_offset
import numpy as np
import rclpy
from rclpy.clock import ClockType
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class CameraCalib(Node):

    def __init__(self):
        super().__init__('camera_calib')
        self.case_topic = self.declare_parameter('case_topic', '/piece_tf_node/case').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.hand_frame = self.declare_parameter(
            'hand_frame', 'crane_x7_gripper_base_link').value
        self.mount_frame = self.declare_parameter(
            'mount_frame', 'camera_bottom_screw_frame').value
        # この角度 [deg] より近い手の向きは、同じ姿勢とみなしてまとめる
        self.yaw_bin = math.radians(self.declare_parameter('yaw_bin_deg', 20.0).value)
        # 1 つの姿勢で、これだけ集まったら使う（手首を回している途中の画像が数枚混ざっても、
        # 別の姿勢として使わないように。止まっている 5 秒で 10 枚ほど集まる）
        self.min_samples = self.declare_parameter('min_samples', 5).value
        self.tf_tolerance = self.declare_parameter('tf_tolerance_sec', 0.2).value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.groups = []  # [{'yaw': rad, 'samples': [...]}]
        self.result = None
        self.create_subscription(String, self.case_topic, self.on_case, 20)
        self.get_logger().info(
            f'collecting {self.case_topic}. Turn the hand to 2 or more yaws above the case.')

    def lookup(self, target, source, stamp):
        try:
            return self.tf_buffer.lookup_transform(target, source, stamp)
        except TransformException:
            try:
                t = self.tf_buffer.lookup_transform(target, source, Time())
            except TransformException:
                return None
            lag = (stamp - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
            if Time.from_msg(t.header.stamp).nanoseconds == 0 or abs(lag) <= self.tf_tolerance:
                return t
            return None

    def on_case(self, msg):
        try:
            c = json.loads(msg.data)
        except ValueError:
            return
        # tf の時刻（ROS の時計）と比べるので、時計の種類をそろえる
        stamp = Time(nanoseconds=int(c['stamp'] * 1e9), clock_type=ClockType.ROS_TIME)
        t = self.lookup(self.base_frame, self.hand_frame, stamp)
        if t is None:
            self.get_logger().warn(
                'no tf of the hand at the image time', throttle_duration_sec=5.0)
            return
        q = t.transform.rotation
        rot = quat_to_matrix((q.x, q.y, q.z, q.w))
        sample = {
            'center': corrected_center(
                c['center'], c['camera'], c['height_tf'], c['height_case']),
            'raw_center': np.asarray(c['center']),
            'hand_rotation': rot,
            'dz': c['height_case'] - c['height_tf'],
            'yaw': hand_yaw(rot),
        }
        group = None
        for g in self.groups:
            if abs(math.remainder(g['yaw'] - sample['yaw'], 2 * math.pi)) < self.yaw_bin:
                group = g
                break
        if group is None:
            group = {'yaw': sample['yaw'], 'samples': []}
            self.groups.append(group)
            self.get_logger().info(
                f'[calib] new hand yaw {math.degrees(sample["yaw"]):.0f} deg')
        group['samples'].append(sample)
        if len(group['samples']) == self.min_samples:
            self.solve()

    def poses(self):
        """手の向きごとに平均した観測（min_samples 以上集まった姿勢だけ）."""
        out = []
        for g in self.groups:
            s = g['samples']
            if len(s) < self.min_samples:
                continue
            out.append({
                'yaw': g['yaw'],
                'n': len(s),
                # 中央値（たまに外れた画像があっても引っぱられない）
                'center': np.median([x['center'] for x in s], axis=0),
                'raw_center': np.median([x['raw_center'] for x in s], axis=0),
                'dz': float(np.median([x['dz'] for x in s])),
                'hand_rotation': s[len(s) // 2]['hand_rotation'],
            })
        return out

    def solve(self):
        poses = self.poses()
        log = self.get_logger()
        for p in poses:
            log.info(
                f'[calib] hand yaw {math.degrees(p["yaw"]):+5.0f} deg ({p["n"]} images): '
                f'case center seen ({p["raw_center"][0]:.4f}, {p["raw_center"][1]:.4f}), '
                f'height corrected ({p["center"][0]:.4f}, {p["center"][1]:.4f}), '
                f'camera {-p["dz"] * 1000:+.1f} mm higher in tf')
        if len(poses) < 2:
            log.info('[calib] need one more hand yaw')
            return
        try:
            r = solve_mount_offset(poses)
        except ValueError as e:
            log.warn(f'[calib] {e}')
            return
        self.result = r
        d = r['delta']
        log.info(
            f'[calib] {len(poses)} yaws: mount offset (in {self.hand_frame}) '
            f'dx {d[0] * 1000:+.1f}, dy {d[1] * 1000:+.1f}, dz {d[2] * 1000:+.1f} mm; '
            f'case center ({r["center"][0]:.4f}, {r["center"][1]:.4f}); '
            f'residual xy max {max(r["residual_xy"]) * 1000:.1f} mm')
        self.report_mount()

    def report_mount(self):
        if self.result is None:
            return
        d = self.result['delta']
        t = self.lookup(self.hand_frame, self.mount_frame, Time())
        if t is None:
            self.get_logger().info(
                f'[calib] add dx/dy/dz above to mount_x/mount_y/mount_z of the camera launch '
                f'(no tf {self.hand_frame} -> {self.mount_frame})')
            return
        m = t.transform.translation
        self.get_logger().info(
            f'[calib] now mount_x {m.x:.4f} mount_y {m.y:.4f} mount_z {m.z:.4f} -> try: '
            f'mount_x:={m.x + d[0]:.4f} mount_y:={m.y + d[1]:.4f} mount_z:={m.z + d[2]:.4f}')


def main():
    rclpy.init()
    node = CameraCalib()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.solve()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
