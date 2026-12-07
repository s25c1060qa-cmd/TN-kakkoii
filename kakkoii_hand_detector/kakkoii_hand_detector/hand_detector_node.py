"""カメラ映像から人差し指の先端を検出し、画像上の座標を配信するノード.

あわせて、手のひらの中心と手の大きさを /hand_state に配信する（kakkoii_escape 用）。
"""
import math

import cv2
import mediapipe as mp
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node

INDEX_FINGER_TIP = 8  # MediaPipe Hands のランドマーク番号（人差し指の先端）
WRIST = 0
MIDDLE_FINGER_MCP = 9
PALM = (0, 5, 9, 13, 17)  # 手首と各指の付け根（手のひらの中心を出すのに使う）


class HandDetector(Node):

    def __init__(self):
        super().__init__('hand_detector')

        # パラメータ（launch や yaml から変更できる）
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('camera_url', '')
        self.declare_parameter('output_topic', '/target_point')
        self.declare_parameter('hand_state_topic', '/hand_state')
        self.declare_parameter('min_detection_confidence', 0.7)
        self.declare_parameter('min_tracking_confidence', 0.7)
        self.declare_parameter('show_window', True)

        camera_index = self.get_parameter('camera_index').value
        output_topic = self.get_parameter('output_topic').value
        self.show_window = self.get_parameter('show_window').value

        self.publisher_ = self.create_publisher(Point, output_topic, 10)
        self.state_publisher_ = self.create_publisher(
            Point, self.get_parameter('hand_state_topic').value, 10)

        self.hands = mp.solutions.hands.Hands(
            max_num_hands=1,
            min_detection_confidence=self.get_parameter('min_detection_confidence').value,
            min_tracking_confidence=self.get_parameter('min_tracking_confidence').value,
        )
        camera_url = self.get_parameter('camera_url').value
        if camera_url:
            camera_index = camera_url
        self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            self.get_logger().error(f'カメラ {camera_index} を開けませんでした')

    def run(self):
        self.get_logger().info('Hand detector started. Press "q" on the window to exit.')
        while rclpy.ok() and self.cap.isOpened():
            ret, frame = self.cap.read()
            if not ret:
                continue

            results = self.hands.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))

            if results.multi_hand_landmarks:
                for hand_landmarks in results.multi_hand_landmarks:
                    tip = hand_landmarks.landmark[INDEX_FINGER_TIP]
                    msg = Point()
                    msg.x = float(tip.x)  # 画像内の正規化座標（0.0〜1.0、左上が原点）
                    msg.y = float(tip.y)
                    msg.z = float(tip.z)
                    self.publisher_.publish(msg)
                    self.publish_hand_state(hand_landmarks.landmark, frame.shape)

            if self.show_window:
                cv2.imshow('Hand Detector', frame)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break

        self.cap.release()
        cv2.destroyAllWindows()

    def publish_hand_state(self, lm, shape):
        """手のひらの中心 (x, y) と手の大きさ (z) を配信する.

        x, y: 画像内の正規化座標（0.0〜1.0、左上が原点）
        z: 手首〜中指の付け根の長さを画像の高さで割った値（手がカメラに近いほど大きい）
        """
        height, width = shape[:2]
        msg = Point()
        msg.x = float(sum(lm[i].x for i in PALM) / len(PALM))
        msg.y = float(sum(lm[i].y for i in PALM) / len(PALM))
        dx = (lm[WRIST].x - lm[MIDDLE_FINGER_MCP].x) * width / height
        dy = lm[WRIST].y - lm[MIDDLE_FINGER_MCP].y
        msg.z = float(math.hypot(dx, dy))
        self.state_publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = HandDetector()
    try:
        node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
