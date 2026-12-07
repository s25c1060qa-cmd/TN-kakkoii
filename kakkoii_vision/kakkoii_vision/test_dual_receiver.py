#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float32MultiArray


class DualReceiverTestNode(Node):
    def __init__(self):
        super().__init__('dual_receiver_test_node')

        # 1. MediaPipe（または色検知）からの /target_point を受信
        self.sub_point = self.create_subscription(
            Point,
            '/target_point',
            self.point_callback,
            10
        )

        # 2. ブロック認識からの /target_block_info を受信
        self.sub_block = self.create_subscription(
            Float32MultiArray,
            '/target_block_info',
            self.block_callback,
            10
        )

        self.get_logger().info('=== 同時受信テスト起動（タイマーなし） ===')
        self.get_logger().info('/target_point と /target_block_info の待機中...')

    # /target_point（指・色）受信時の処理
    def point_callback(self, msg: Point):
        self.get_logger().info(
            f'[Point(指/色)] x: {msg.x:.3f}, y: {msg.y:.3f}, z(距離/ID): {msg.z:.3f}',
            throttle_duration_sec=0.5  # ログが速すぎないよう0.5秒に1回表示
        )

    # /target_block_info（ブロック認識）受信時の処理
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
            f'[Block(四角)] 位置:({norm_x:.2f}, {norm_y:.2f}) 距離:{depth_m:.2f}m 角度:{angle:.0f}° 幅:{width:.0f}px [{is_locked}]',
            throttle_duration_sec=0.5  # 同じく0.5秒に1回表示
        )


def main(args=None):
    rclpy.init(args=args)
    node = DualReceiverTestNode()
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
