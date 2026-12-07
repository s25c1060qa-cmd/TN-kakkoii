"""カメラ映像から人差し指の先端を検出し、画像上の座標を配信するノード.

あわせて、手のひらの中心と手の大きさを /hand_state に配信する（kakkoii_escape 用）。

映像の入力は 3 通り（上から優先）:
  - image_topic を指定 : ROS の画像トピックを使う
                         （スマホ＋v4l2_camera や RealSense の /camera/camera/color/image_raw など。
                           同じトピックを色の認識ノードも読めるので、1 台のカメラで手と色を両方判断できる）
  - camera_url を指定  : URL の映像を OpenCV で開く（例: http://172.21.80.1:8080/stream.mjpg）
  - どちらも空（既定） : camera_index のカメラを OpenCV で直接開く
camera_url / camera_index のときに publish_image:=true にすると、読んだ映像を
image_out_topic に配信するので、色の認識ノードが同じ映像を使える。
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
        self.declare_parameter('image_topic', '')
        self.declare_parameter('publish_image', False)
        self.declare_parameter('image_out_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('output_topic', '/target_point')
        self.declare_parameter('hand_state_topic', '/hand_state')
        self.declare_parameter('min_detection_confidence', 0.7)
        self.declare_parameter('min_tracking_confidence', 0.7)
        self.declare_parameter('show_window', True)

        camera_index = self.get_parameter('camera_index').value
        camera_url = self.get_parameter('camera_url').value
        self.image_topic = self.get_parameter('image_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.show_window = self.get_parameter('show_window').value
        self.quit_requested = False

        self.publisher_ = self.create_publisher(Point, output_topic, 10)
        self.state_publisher_ = self.create_publisher(
            Point, self.get_parameter('hand_state_topic').value, 10)

        self.hands = mp.solutions.hands.Hands(
            max_num_hands=1,
            min_detection_confidence=self.get_parameter('min_detection_confidence').value,
            min_tracking_confidence=self.get_parameter('min_tracking_confidence').value,
        )

        self.cap = None
        self.image_pub = None
        if self.image_topic:
            # ROS の画像トピックから受け取る（cv_bridge はこのときだけ使う）
            from cv_bridge import CvBridge
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image
            self.bridge = CvBridge()
            self.create_subscription(
                Image, self.image_topic, self.image_callback, qos_profile_sensor_data)
            self.get_logger().info(f'画像トピック {self.image_topic} を使います')
        else:
            source = camera_url if camera_url else camera_index
            self.cap = cv2.VideoCapture(source)
            if not self.cap.isOpened():
                self.get_logger().error(f'カメラ {source} を開けませんでした')
            if self.get_parameter('publish_image').value:
                # 読んだ映像を配信して、色の認識ノードと共有する
                from cv_bridge import CvBridge
                from sensor_msgs.msg import Image
                self.bridge = CvBridge()
                out = self.get_parameter('image_out_topic').value
                self.image_pub = self.create_publisher(Image, out, 10)
                self.get_logger().info(f'カメラ映像を {out} に配信します')

    def run(self):
        self.get_logger().info('Hand detector started. Press "q" on the window to exit.')
        if self.cap is None:
            # 画像トピックのときは、届くたびに image_callback で処理する
            while rclpy.ok() and not self.quit_requested:
                rclpy.spin_once(self, timeout_sec=0.1)
        else:
            while rclpy.ok() and self.cap.isOpened() and not self.quit_requested:
                ret, frame = self.cap.read()
                if not ret:
                    continue
                if self.image_pub is not None:
                    msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = 'camera'
                    self.image_pub.publish(msg)
                self.process(frame)
                rclpy.spin_once(self, timeout_sec=0.0)
            self.cap.release()
        cv2.destroyAllWindows()

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'画像の変換に失敗しました: {e}')
            return
        self.process(frame)

    def process(self, frame):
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
                self.quit_requested = True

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
