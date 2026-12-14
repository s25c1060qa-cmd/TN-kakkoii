# SPDX-FileCopyrightText: 2026 Taisei Yamazaki
# SPDX-License-Identifier: Apache 2.0

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float32MultiArray


class TripleReceiverTestNode(Node):
    def __init__(self):
        super().__init__('triple_receiver_test_node')

        # 1. 指（MediaPipe）からの /target_point を受信
        self.sub_finger = self.create_subscription(
            Point,
            '/target_point',
            self.finger_callback,
            10
        )

        # 2. カラー検知からの /target_color_point を受信（★追加）
        self.sub_color = self.create_subscription(
            Point,
            '/target_color_point',
            self.color_callback,
            10
        )

        # 3. ブロック認識からの /target_block_info を受信
        self.sub_block = self.create_subscription(
            Float32MultiArray,
            '/target_block_info',
            self.block_callback,
            10
        )

        self.get_logger().info('=== 3系統（指・カラー・ブロック）同時受信テスト起動 ===')

    # 指（MediaPipe）受信時の処理
    def finger_callback(self, msg: Point):
        self.get_logger().info(
            f'[Finger(指)]   x: {msg.x:.3f}, y: {msg.y:.3f}, z: {msg.z:.3f}',
            throttle_duration_sec=0.5
        )

    # カラー検知受信時の処理（★追加）
    def color_callback(self, msg: Point):
        self.get_logger().info(
            f'[Color(色)]    x: {msg.x:.3f}, y: {msg.y:.3f}, z(ID): {msg.z:.3f}',
            throttle_duration_sec=0.5
        )

    # ブロック認識受信時の処理
    def block_callback(self, msg: Float32MultiArray):
        if len(msg.data) < 5:
            return

        norm_x = msg.data[0]
        norm_y = msg.data[1]
        angle = msg.data[2]
        width = msg.data[3]
        is_locked = 'ロック中' if msg.data[4] >= 0.5 else '計測中'
        depth_m = msg.data[5] if len(msg.data) >= 6 else 0.0

        self.get_logger().info(
            f'[Block(四角)]  位置:({norm_x:.2f}, {norm_y:.2f}) 距離:{depth_m:.2f}m 角度:{angle:.0f}° 幅:{width:.0f}px [{is_locked}]',
            throttle_duration_sec=0.5
        )


def main(args=None):
    rclpy.init(args=args)
    node = TripleReceiverTestNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
