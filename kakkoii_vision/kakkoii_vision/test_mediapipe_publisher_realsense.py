# SPDX-FileCopyrightText: 2026 Taisei Yamazaki
# SPDX-License-Identifier: Apache -2.0

import cv2
import mediapipe as mp
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Point
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

class MediaPipeTestPublisher(Node):
    def __init__(self):
        super().__init__('mediapipe_test_publisher')
        
        self.publisher_ = self.create_publisher(Point, '/target_point', 10)
        self.bridge = CvBridge()

        # QoSをSensorData（BEST_EFFORT）に設定して画像ロストを防止
        self.sub_color = self.create_subscription(
            Image, '/camera/camera/color/image_raw', self.color_callback, qos_profile_sensor_data)
        self.sub_depth = self.create_subscription(
            Image, '/camera/camera/aligned_depth_to_color/image_raw', self.depth_callback, qos_profile_sensor_data)

        self.latest_depth_img = None
        self.received_first_color = False

        # MediaPipe Hands
        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            max_num_hands=1,
            min_detection_confidence=0.6,
            min_tracking_confidence=0.6
        )

        self.get_logger().info('MediaPipe ノード起動: 画像受信を待機中...')

    def depth_callback(self, msg):
        try:
            self.latest_depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f'Depth変換エラー: {e}')

    def color_callback(self, msg):
        if not self.received_first_color:
            self.get_logger().info('★ カラー画像を受信しました！画面を開きます。')
            self.received_first_color = True

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Color変換エラー: {e}')
            return

        h, w, _ = frame.shape
        frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        results = self.hands.process(frame_rgb)

        if results.multi_hand_landmarks:
            for hand_landmarks in results.multi_hand_landmarks:
                index_tip = hand_landmarks.landmark[8]
                px = int(index_tip.x * w)
                py = int(index_tip.y * h)

                depth_m = 0.0
                # 深度画像が届いている場合のみ実距離を取得
                if self.latest_depth_img is not None and 0 <= px < w and 0 <= py < h:
                    depth_mm = self.latest_depth_img[py, px]
                    depth_m = float(depth_mm) / 1000.0

                msg_out = Point()
                msg_out.x = float(index_tip.x)
                msg_out.y = float(index_tip.y)
                msg_out.z = depth_m
                self.publisher_.publish(msg_out)

                cv2.circle(frame, (px, py), 6, (0, 255, 0), -1)
                txt = f"{depth_m:.2f}m" if self.latest_depth_img is not None else "No Depth"
                cv2.putText(frame, txt, (px + 10, py - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        cv2.imshow('MediaPipe Tracker Test', frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = MediaPipeTestPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
