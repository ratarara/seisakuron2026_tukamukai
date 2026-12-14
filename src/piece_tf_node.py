#!/usr/bin/env python3
# ピースを色で見つけ、位置と向きを tf piece_<種類>_<番号> として出すノード
#
# fill_4x4（piece_source:=tf）が、この tf を読んでピースをつかみ、置く向きまで手首を回す。
#   ros2 run tukamukai piece_tf_node.py
#
# - 色と形：7 種類。色の近いもの（赤・オレンジ・黄、水色・青）はまとめて切り出し、形で見分ける
#   （piece_detect.py。色の範囲は堀さんの perception/scripts/piece_detector.py をもとにした）
# - 向き：ソルバーと同じ形を回して領域と重ね、一番よく重なる角度（C++ の piece_angle と同じ方法、
#   docs/piece_angle.md）
# - 位置：取っ手（領域の重心）を通るカメラの視線と、ピースの上面の高さ（plane_z）の平面との交点。
#   tf2 でカメラのフレームから base_link に直す（demo.launch.py use_d435:=true が必要）
# - アームが動いている間の画像では tf を出さない（カメラの位置の変化で判定）
# - 確認用に、見つけたピースと角度を描いた画像を ~/image に出す
# - ケース：マスに 1 マスおきに塗った黒い円の並びから、ケースの位置と向きを求めて
#   tf tukamukai_case（マス (0, 0) の外側の角、x が行・y が列の向き）として出す（case_dots.py）。
#   ピースを置くと円が隠れるので、ケースが空のうちに見る

from collections import deque
import json
import math

from case_rim import guess_board_size, locate_case
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
import numpy as np
from piece_detect import detect_pieces, piece_cells, rotate
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


def quat_rotate(q, v):
    """クォータニオン q（x, y, z, w）でベクトル v を回す."""
    qx, qy, qz, qw = q
    u = np.array([qx, qy, qz])
    v = np.array(v, dtype=float)
    return 2 * np.dot(u, v) * u + (qw * qw - np.dot(u, u)) * v + 2 * qw * np.cross(u, v)


class PieceTfNode(Node):

    def __init__(self):
        super().__init__('piece_tf_node')
        self.image_topic = self.declare_parameter('image_topic', '/camera/color/image_raw').value
        self.info_topic = self.declare_parameter(
            'camera_info_topic', '/camera/color/camera_info').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        # ピースの上面の高さ [m]（base_link から）。机の面 ＋ ピースの厚み 5 mm
        self.plane_z = self.declare_parameter('plane_z', 0.005).value
        self.min_area = self.declare_parameter('min_area_px', 500.0).value
        self.min_score = self.declare_parameter('min_score', 0.8).value
        # still_window_sec 秒前の画像からカメラがこれ以上動いていたら、tf を出さない [m]、[deg]
        self.still_window = self.declare_parameter('still_window_sec', 0.3).value
        # 画像の時刻のカメラの位置（tf）がまだ届いていないときは、届いている一番新しい tf を使う。
        # ただし画像の時刻との差がこれ以下のときだけ [s]（関節の角度の tf は 1 秒に 20 回ほどしか
        # 来ない。tf を出すのはカメラが止まっているときだけなので、少しの差なら位置は同じ）
        self.tf_tolerance = self.declare_parameter('tf_tolerance_sec', 0.2).value
        self.max_rate = self.declare_parameter('max_rate_hz', 3.0).value
        self.last_processed = None
        self.still_m = self.declare_parameter('still_tolerance_m', 0.002).value
        self.still_deg = self.declare_parameter('still_tolerance_deg', 1.0).value
        self.show_window = self.declare_parameter('show_window', False).value
        # ケース（黒い円の模様）を探すか。マスの数（4×4 なら 4）、1 マスの大きさ [m]、
        # 円の面の高さ [m]（base_link から。すり鉢の底）、ケースの向きの目安 [deg]
        self.case_detect = self.declare_parameter('case_detect', True).value
        # 0 なら自動：始めに 8×8・4×4 の順に円の並びを当てはめ、大きさを決める（2026-12-14）。
        # 決まるまでは tf tukamukai_case を出さない。見分けた結果は ~/board に出す（decide_board）
        self.case_cells = self.declare_parameter('case_cells', 4).value
        self.case_cell = self.declare_parameter('case_cell_m', 0.020).value
        # 円の面（すり鉢の底）は机から 10 mm（2026-11-30 に定規で測った。#94）
        self.case_mark_z = self.declare_parameter('case_mark_z', 0.010).value
        # 自動のときの円の面の高さ（8×8 は円がすり鉢の斜面にあり 7 mm、2026-12-14）
        self.case_mark_z_by_cells = {
            8: self.declare_parameter('case_mark_z_8x8', 0.007).value,
            4: self.declare_parameter('case_mark_z_4x4', 0.010).value,
        }
        self.case_yaw_ref = math.radians(self.declare_parameter('case_yaw_deg', 0.0).value)
        # 枠の上の面の 2 辺（手前と右）が黒い（2026-12-07）。黒い 2 辺が交わる角がマス (0, 0) の角。
        # 枠の外側の角から格子の角までの距離 [m]、枠の上の面の幅 [m]、枠の上の面の高さ [m]。
        # 負の値なら盤の大きさで決める（8×8 は外形 168・黒い帯 3 mm を 12/7 に実物で確認、4×4 は仮の値）
        self.case_inset_param = self.declare_parameter('case_inset_m', -1.0).value
        self.case_rim_width_param = self.declare_parameter('case_rim_width_m', -1.0).value
        self.case_auto = self.case_cells == 0
        # 自動のとき：同じ大きさが続けて board_confirm_frames 回見えたら決める
        self.board_confirm = self.declare_parameter('board_confirm_frames', 3).value
        self.board_streak = (None, 0)
        if not self.case_auto:
            self.set_case_cells(self.case_cells, self.case_mark_z)
        self.case_rim_z = self.declare_parameter('case_rim_z', 0.016).value
        # マス (0, 0) に円があるか（8×8・4×4 とも、ない）
        self.case_dot_at_origin = self.declare_parameter('case_dot_at_origin', False).value

        self.bridge = CvBridge()
        self.K = None
        self.camera_history = deque()  # (時刻 [s], カメラの位置と向き)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.image_pub = self.create_publisher(Image, '~/image', 1)
        # ケースを測った値（JSON）。カメラの取り付け位置の校正（camera_calib.py）が使う
        self.case_pub = self.create_publisher(String, '~/case', 10)
        # case_cells:=0 のとき、見分けた盤の大きさ（JSON、decide_board）。fill_4x4 が読む
        self.board_pub = self.create_publisher(String, '~/board', 10)
        self.image_frame = ''
        self.create_subscription(CameraInfo, self.info_topic, self.on_info, 1)
        self.create_subscription(Image, self.image_topic, self.on_image, 1)
        self.get_logger().info(
            f'listening to {self.image_topic}; publishing tf piece_<kind>_<n> '
            f'in {self.base_frame} (plane_z={self.plane_z:.3f} m)')

    def case_settings(self, n):
        """n×n の盤の (格子の角までの距離, 枠の黒い帯の幅) [m]（引数で決めていなければ盤の大きさで）."""
        inset = self.case_inset_param if self.case_inset_param >= 0 else (
            0.004 if n == 8 else 0.005)
        rim_width = self.case_rim_width_param if self.case_rim_width_param > 0 else (
            0.003 if n == 8 else 0.005)
        return inset, rim_width

    def set_case_cells(self, n, mark_z):
        self.case_cells = n
        self.case_mark_z = mark_z
        self.case_inset, self.case_rim_width = self.case_settings(n)

    def guess_board(self, bgr, camera):
        """8×8・4×4 のどちらのケースが写っているか（case_rim.guess_board_size）."""
        h, w = bgr.shape[:2]

        def project(px, py, z):
            pos = self.project(camera, px, py, z)
            return None if pos is None else pos[:2]

        def visible(x, y, z):
            p = self.to_pixel(camera, (x, y), z)
            return p is not None and 0 <= p[0] < w and 0 <= p[1] < h

        settings = {n: (*self.case_settings(n), self.case_mark_z_by_cells[n]) for n in (8, 4)}
        g = guess_board_size(bgr, project, visible, self.case_cell, settings, self.case_rim_z,
                             self.case_yaw_ref, self.case_dot_at_origin)
        return None if g is None else (g[0], g[2])

    def on_info(self, msg):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)

    def detect(self, bgr):
        """色と形でピースを見つける（piece_detect.detect_pieces）."""
        return detect_pieces(bgr, self.min_area, self.min_score)

    def on_image(self, msg):
        # 処理が重いので、max_rate_hz より多くは処理しない（止まって撮るので、これで足りる）
        now = self.get_clock().now()
        if self.last_processed is not None and \
                (now - self.last_processed).nanoseconds * 1e-9 < 1.0 / self.max_rate:
            return
        self.last_processed = now

        # カメラの位置（base_link から）。取れなければ画像の上だけで表示する
        camera = None
        status = ''
        if self.K is None:
            status = 'no camera_info'
        else:
            # tf を待たない（待っている間は、同じスレッドで tf を受け取れないため）
            t = None
            stamp = Time.from_msg(msg.header.stamp)
            try:
                t = self.tf_buffer.lookup_transform(
                    self.base_frame, msg.header.frame_id, stamp)
            except TransformException:
                try:
                    latest = self.tf_buffer.lookup_transform(
                        self.base_frame, msg.header.frame_id, Time())
                    lag = (stamp - Time.from_msg(latest.header.stamp)).nanoseconds * 1e-9
                    # 時刻 0 は static tf（カメラの位置を固定で与えたとき）
                    if Time.from_msg(latest.header.stamp).nanoseconds == 0 or \
                            abs(lag) <= self.tf_tolerance:
                        t = latest
                    else:
                        status = f'tf too old ({lag:.2f} s)'
                except TransformException as e:
                    status = f'no tf {self.base_frame} <- {msg.header.frame_id}'
                    self.get_logger().warn(f'{status}: {e}', throttle_duration_sec=5.0)
            if t is not None:
                tr, rot = t.transform.translation, t.transform.rotation
                camera = (np.array([tr.x, tr.y, tr.z]), (rot.x, rot.y, rot.z, rot.w))

        self.image_frame = msg.header.frame_id
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        raw = bgr.copy()  # ケースは、ピースの線などを描く前の画像で探す
        pieces = self.detect(bgr)

        stamp_sec = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        still = camera is not None and self.is_still(stamp_sec, camera)
        if camera is not None and not still:
            status = 'camera moving'
        counts = {}
        for kind, yaw, cx, cy, cell_px, score, contour in pieces:
            n = counts.get(kind, 0)
            counts[kind] = n + 1
            name = f'piece_{kind}_{n}'
            label = f'{name} {math.degrees(yaw):.0f}deg ({score:.2f})'
            if camera is not None:
                pos, robot_yaw = self.to_robot(camera, cx, cy, yaw)
                if pos is not None:
                    label += f' -> ({pos[0]:.3f}, {pos[1]:.3f}) {math.degrees(robot_yaw):.0f}deg'
                    if still:
                        self.send_tf(msg.header.stamp, name, pos, robot_yaw)
            self.draw(bgr, kind, yaw, cx, cy, cell_px, contour, label)
        if camera is not None and self.case_detect:
            if self.case_auto:
                self.decide_board(bgr, camera, still, raw, msg.header.stamp)
            if self.case_cells != 0:
                self.detect_case(bgr, camera, still, msg.header.stamp, raw)
            else:
                cv2.putText(bgr, 'case: size not decided yet', (10, 50),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)
        if status:
            cv2.putText(bgr, status, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        out = self.bridge.cv2_to_imgmsg(bgr, encoding='bgr8')
        out.header = msg.header
        self.image_pub.publish(out)
        if self.show_window:
            cv2.imshow('piece_tf_node', bgr)
            cv2.waitKey(1)

    def is_still(self, now, camera):
        """still_window_sec 秒前からカメラがほとんど動いていなければ True."""
        history = self.camera_history
        history.append((now, camera))
        while len(history) > 1 and now - history[1][0] >= self.still_window:
            history.popleft()  # 窓より古いものは、窓のちょうど外側の 1 つだけ残す
        then, prev = history[0]
        if now - then < self.still_window:
            return False  # まだ窓の長さ分の記録がない
        moved = np.linalg.norm(camera[0] - prev[0])
        dot = abs(float(np.dot(camera[1], prev[1])))
        turned = math.degrees(2 * math.acos(min(1.0, dot)))
        return moved <= self.still_m and turned <= self.still_deg

    def decide_board(self, bgr, camera, still, raw, stamp):
        """case_cells:=0：止まって撮った画像ごとに盤の大きさを見分ける.

        同じ大きさが board_confirm_frames 回続いたら、その大きさでケースを探す（違う大きさが
        続けて見えるまで変えない。ピースで円が隠れても変わらない）。~/board に、この画像での
        見分けた結果（guess）と続いた回数（streak）、今の大きさ（cells）を出す
        """
        if not still:
            return
        g = self.guess_board(raw, camera)
        n = 0 if g is None else g[0]
        last, count = self.board_streak
        self.board_streak = (n, count + 1 if n == last else 1)
        streak = self.board_streak[1]
        if n and streak >= self.board_confirm and n != self.case_cells:
            found, expected, outside = g[1]
            self.set_case_cells(n, self.case_mark_z_by_cells[n])
            self.get_logger().info(
                f'[case] board size: {n}x{n} (auto; dots {found}/{expected} in view, '
                f'{outside} outside)')
        if n == 0:
            text = 'case size: ? (no 8x8 / 4x4 dot pattern)'
        else:
            text = f'case size: {n}x{n} ({min(streak, self.board_confirm)}/{self.board_confirm})'
        cv2.putText(bgr, text, (10, 116), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(bgr, text, (10, 116), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 1)
        self.board_pub.publish(String(data=json.dumps({
            'stamp': Time.from_msg(stamp).nanoseconds * 1e-9, 'cells': int(self.case_cells),
            'guess': int(n), 'streak': int(streak), 'confirm': int(self.board_confirm)})))

    def detect_case(self, bgr, camera, still, stamp, raw=None):
        """ケースを探して tf tukamukai_case を出す（case_rim.locate_case）.

        円が十分見えれば円で合わせて黒い 2 辺で角を決め、円が隠れていれば黒い 2 辺の L の字で見つける
        """
        def project(px, py, z):
            pos = self.project(camera, px, py, z)
            return None if pos is None else pos[:2]

        r = locate_case(
            bgr if raw is None else raw, project, self.case_cells, self.case_cell,
            self.case_inset, self.case_rim_width, self.case_mark_z, self.case_rim_z,
            self.case_yaw_ref, self.case_dot_at_origin)
        if r is None:
            text = f'case: no {self.case_cells}x{self.case_cells} dots, no black rim L'
            cv2.putText(bgr, text,
                        (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)
            return
        corner, yaw = r['corner'], r['yaw']
        fit = r.get('fit')
        # 円：使った円は緑、使わなかった円は赤（L の字で見つけたときは白）
        inliers = {int(k) for k in fit['inliers']} if fit is not None else set()
        for k, (px, py) in enumerate(r['dots_px']):
            color = (255, 255, 255) if fit is None else (
                (0, 255, 0) if k in inliers else (0, 0, 255))
            cv2.circle(bgr, (int(px), int(py)), 4, color, 2)
        if 'rim' in r:   # 黒い L の字（枠の上の面の線）
            rim = r['rim']
            for axis, length in ((rim['x'], rim['lengths'][0]), (rim['y'], rim['lengths'][1])):
                pa = self.to_pixel(camera, rim['point'], self.case_rim_z)
                pb = self.to_pixel(camera, rim['point'] + axis * length, self.case_rim_z)
                if pa is not None and pb is not None:
                    cv2.line(bgr, pa, pb, (0, 255, 255), 2)
        # マスの格子を画像に描く（机の上の点を画像に戻す）
        n, c = self.case_cells, self.case_cell
        rot = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        for i in range(n + 1):
            for a, b in (((i, 0), (i, n)), ((0, i), (n, i))):
                pa = self.to_pixel(camera, corner + rot @ (np.array(a) * c), self.case_mark_z)
                pb = self.to_pixel(camera, corner + rot @ (np.array(b) * c), self.case_mark_z)
                if pa is not None and pb is not None:
                    cv2.line(bgr, pa, pb, (255, 0, 255), 1)
        # マス (0, 0) の角（黒い角）に印
        p0 = self.to_pixel(camera, corner, self.case_mark_z)
        if p0 is not None:
            cv2.circle(bgr, p0, 7, (0, 255, 255), 2)
        label = f'case ({corner[0]:.3f}, {corner[1]:.3f}) {math.degrees(yaw):.1f}deg {r["method"]}'
        if fit is not None:
            label += (f' dots {fit["used"]}/{fit["expected"]} rms {fit["rms"] * 1000:.1f}mm '
                      f'pitch {fit["pitch"] * 1000:.1f}mm')
        else:
            label += f' dots {r["dots_used"]}'
        cv2.putText(bgr, label, (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
        cv2.putText(bgr, label, (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
        if r['method'] in ('dots', 'dots+parity'):
            cv2.putText(bgr, 'black rim not clear: corner chosen by case_yaw_deg', (10, 94),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
        if fit is None:
            # 円が足りないときは、位置だけ出す（カメラの高さの確認と校正には使わない）
            if still:
                self.send_tf(stamp, 'tukamukai_case', [corner[0], corner[1]], yaw, z=0.0)
            return
        # ケースのマスの間隔（case_cell_m）は決まっているので、測った間隔との比から、
        # カメラの円の面からの高さを逆算できる（真下に近い向きで見ているとき）。
        # tf の高さとの差が大きければ、カメラの位置（腕のたわみ・取り付け位置）がずれている
        height_tf = camera[0][2] - self.case_mark_z
        height_case = height_tf * self.case_cell / fit['pitch']
        check = (f'camera height: tf {height_tf * 1000:.0f}mm, from case dots '
                 f'{height_case * 1000:.0f}mm (diff {(height_tf - height_case) * 1000:+.0f}mm)')
        cv2.putText(bgr, check, (10, 72), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
        cv2.putText(bgr, check, (10, 72), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
        if still:
            self.get_logger().info(
                f'[case] corner ({corner[0]:.3f}, {corner[1]:.3f}) yaw '
                f'{math.degrees(yaw):.1f} deg ({r["method"]}), '
                f'pitch {fit["pitch"] * 1000:.1f} mm, {check}',
                throttle_duration_sec=5.0)
        if still:
            self.send_tf(stamp, 'tukamukai_case', [corner[0], corner[1]], yaw, z=0.0)
            center = corner + rot @ np.array([n * c / 2, n * c / 2])
            self.case_pub.publish(String(data=json.dumps({
                'stamp': Time.from_msg(stamp).nanoseconds * 1e-9,
                'frame_id': self.image_frame,
                'corner': [float(corner[0]), float(corner[1])],
                'center': [float(center[0]), float(center[1])],
                'yaw': float(yaw), 'pitch': float(fit['pitch']), 'cell': float(self.case_cell),
                'rms': float(fit['rms']), 'used': int(fit['used']), 'method': r['method'],
                'camera': [float(v) for v in camera[0]], 'mark_z': float(self.case_mark_z),
                'height_tf': float(height_tf), 'height_case': float(height_case),
            })))

    def project(self, camera, px, py, z):
        """画像上の点 [px] を通る視線と、高さ z [m] の水平面との交点（base_link）."""
        origin, q = camera
        k = self.K
        ray = np.array([(px - k[0, 2]) / k[0, 0], (py - k[1, 2]) / k[1, 1], 1.0])
        d = quat_rotate(q, ray)
        if abs(d[2]) < 1e-6:
            return None
        s = (z - origin[2]) / d[2]
        return origin + s * d if s > 0 else None

    def to_pixel(self, camera, xy, z):
        """base_link の点 (x, y, z) が写る画像上の位置 [px]。カメラの後ろなら None."""
        origin, q = camera
        inv = (-q[0], -q[1], -q[2], q[3])
        v = quat_rotate(inv, np.array([xy[0], xy[1], z]) - origin)
        if v[2] <= 1e-6:
            return None
        k = self.K
        return (int(round(k[0, 0] * v[0] / v[2] + k[0, 2])),
                int(round(k[1, 1] * v[1] / v[2] + k[1, 2])))

    def to_robot(self, camera, cx, cy, image_yaw):
        """画像上の点と向きを、base_link での位置と yaw にする（ピースの上面との交点）."""
        q = camera[1]
        pos = self.project(camera, cx, cy, self.plane_z)
        if pos is None:
            return None, None
        # 画像の下向き（光軸のフレームの y 軸）が base_link で向いている角度 ＋ 画像上の向き
        down = quat_rotate(q, [0.0, 1.0, 0.0])
        robot_yaw = math.remainder(math.atan2(down[1], down[0]) + image_yaw, 2 * math.pi)
        return pos, robot_yaw

    def send_tf(self, stamp, name, pos, yaw, z=None):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.base_frame
        t.child_frame_id = name
        t.transform.translation.x = float(pos[0])
        t.transform.translation.y = float(pos[1])
        t.transform.translation.z = float(self.plane_z if z is None else z)
        t.transform.rotation.z = math.sin(yaw / 2)
        t.transform.rotation.w = math.cos(yaw / 2)
        self.tf_broadcaster.sendTransform(t)

    @staticmethod
    def draw(bgr, kind, yaw, cx, cy, cell_px, contour, label):
        cv2.drawContours(bgr, [contour], 0, (255, 255, 255), 1)
        for cell in piece_cells(kind, yaw, cell_px, cx, cy):
            cv2.polylines(bgr, [np.round(np.array(cell)).astype(np.int32)], True, (0, 0, 0), 2)
        dx, dy = rotate(0.0, 1.5 * cell_px, yaw)
        cv2.arrowedLine(bgr, (int(cx), int(cy)), (int(cx + dx), int(cy + dy)), (0, 0, 255), 2,
                        tipLength=0.25)
        at = (int(cx - 40), int(cy - 0.9 * cell_px))
        cv2.putText(bgr, label, at, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
        cv2.putText(bgr, label, at, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)


def main():
    rclpy.init()
    node = PieceTfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
