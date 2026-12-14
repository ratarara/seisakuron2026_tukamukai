#!/usr/bin/env python3
# デモの画面：認識した画像と、ソルバーの解（今何個目か）を並べて 1 枚の画像にする（#35）
#
#   ros2 run tukamukai demo_view.py
#   ros2 run rqt_image_view rqt_image_view /demo_view/image
#
# - 左：認識のノード（piece_tf_node.py）が出す、ピースとケースを描いた画像
# - 右：fill_4x4 が /tukamukai/plan に出す解の盤面と、置く順番・今運んでいるピース
# - 左下：認識したピースの地図（fill_4x4 が /tukamukai/seen に出す、覚えているピース。上から見た図）
# 描き方は demo_board.py。show_window:=true で、ウィンドウにも出す（全画面にして見せる用）

import cv2
from cv_bridge import CvBridge
from demo_board import parse_plan, parse_seen, render
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image
from std_msgs.msg import String


class DemoView(Node):

    def __init__(self):
        super().__init__('demo_view')
        self.image_topic = self.declare_parameter('image_topic', '/piece_tf_node/image').value
        self.height = self.declare_parameter('height', 480).value
        self.rate = self.declare_parameter('rate_hz', 4.0).value
        self.show_window = self.declare_parameter('show_window', False).value
        # カメラの画像の下に描く、認識したピースの地図の高さ [px]（0 で描かない）
        self.map_height = self.declare_parameter('map_height', 400).value
        self.seen = None
        self.bridge = CvBridge()
        self.camera = None
        self.plan = None
        self.tick = 0
        self.pub = self.create_publisher(Image, '~/image', 1)
        self.create_subscription(Image, self.image_topic, self.on_image, 1)
        # fill_4x4 は最後の 1 つを残して出すので、後から起動しても受け取れる
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/tukamukai/plan', self.on_plan, latched)
        self.create_subscription(String, '/tukamukai/seen', self.on_seen, latched)
        self.create_timer(1.0 / self.rate, self.on_timer)
        self.get_logger().info(
            f'showing {self.image_topic} and /tukamukai/plan on {self.get_name()}/image')

    def on_image(self, msg):
        self.camera = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def on_plan(self, msg):
        plan = parse_plan(msg.data)
        if plan is None:
            self.get_logger().warn(f'could not read /tukamukai/plan: {msg.data[:80]}')
            return
        self.plan = plan

    def on_seen(self, msg):
        seen = parse_seen(msg.data)
        if seen is not None:
            self.seen = seen

    def on_timer(self):
        self.tick += 1
        image = render(self.plan, self.camera, height=self.height, blink=self.tick % 2 == 0,
                       seen=self.seen, map_height=self.map_height)
        self.pub.publish(self.bridge.cv2_to_imgmsg(image, encoding='bgr8'))
        if self.show_window:
            cv2.imshow('tukamukai demo', image)
            cv2.waitKey(1)


def main():
    rclpy.init()
    node = DemoView()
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
