"""つなぎ役ノード vision_hub：1 台のカメラ（スマホ）で手とブロックの色を両方判断し、各ノードに配る.

チームのプログラムをつなぐときの食い違いを、ここで 1 か所にまとめて解消する。
  - カメラの取り合い  : カメラを開くのはこのノードだけ。映像は /camera/camera/color/image_raw に配信するので、
                        RealSense 用に書かれたチームのノード（色・ブロック・指の認識）もそのまま動く
  - トピックの意味の違い: 手は /hand_state、色は /block_color と、役割ごとに別のトピックに分ける
  - 「手が無い」の約束 : /target_point（渡辺さんの kakkoii 用）は毎フレーム送り、手が無ければ -1
  - 肌が赤と判定される: 手のまわりを色の判定から外す

配信するトピック
  /hand_state   (geometry_msgs/Point) 手のひらの中心 x, y（画像の正規化座標）, z = 手の大きさ。手が無いときは送らない
  /block_color  (geometry_msgs/Point) 一番大きいブロックの中心 x, y, z = 1.0 赤 / 2.0 青。無いときは送らない
  /target_point (geometry_msgs/Point) 人差し指の先 x, y, z。手が無いときは -1, -1, -1（publish_target_point:=true のとき）
  /camera/camera/color/image_raw (sensor_msgs/Image) カメラ映像（publish_image:=true のとき）

色の判定（HSV の範囲・面積のしきい値）は kakkoii_vision の color_mediapipe_publisher_realsense.py
（竹口・山崎）と同じ値を使っている。
"""
import math
import time

import cv2
import mediapipe as mp
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node

INDEX_FINGER_TIP = 8
WRIST = 0
MIDDLE_FINGER_MCP = 9
PALM = (0, 5, 9, 13, 17)

# color_mediapipe_publisher_realsense.py と同じ HSV の範囲
RED_RANGES = [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (180, 255, 255))]
BLUE_RANGES = [((100, 120, 70), (130, 255, 255))]


class VisionHub(Node):

    def __init__(self):
        super().__init__('vision_hub')

        # ---- 映像の入力（上から優先）
        self.declare_parameter('image_topic', '')    # ROS の画像トピックから読む場合
        self.declare_parameter('camera_url', '')     # URL から読む場合
        self.declare_parameter('camera_index', 4)    # /dev/videoN の N（スマホは 4）
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        # ---- 出力
        self.declare_parameter('hand_state_topic', '/hand_state')
        self.declare_parameter('color_topic', '/block_color')
        self.declare_parameter('publish_target_point', False)
        self.declare_parameter('target_point_topic', '/target_point')
        self.declare_parameter('publish_image', True)
        self.declare_parameter('image_out_topic', '/camera/camera/color/image_raw')
        # ---- 判定
        self.declare_parameter('min_detection_confidence', 0.6)
        self.declare_parameter('min_tracking_confidence', 0.6)
        self.declare_parameter('min_area', 500.0)      # これより小さい色のかたまりは無視（チームと同じ）
        self.declare_parameter('hand_margin', 0.25)    # 手のまわりを色の判定から外す範囲（手の大きさに対する割合）
        self.declare_parameter('mirror', False)        # 映像を左右反転するか
        self.declare_parameter('show_window', True)

        gp = self.get_parameter
        self.image_topic = gp('image_topic').value
        self.min_area = float(gp('min_area').value)
        self.hand_margin = float(gp('hand_margin').value)
        self.mirror = bool(gp('mirror').value)
        self.show_window = bool(gp('show_window').value)
        self.quit_requested = False

        self.hand_pub = self.create_publisher(Point, gp('hand_state_topic').value, 10)
        self.color_pub = self.create_publisher(Point, gp('color_topic').value, 10)
        self.target_pub = None
        if gp('publish_target_point').value:
            self.target_pub = self.create_publisher(Point, gp('target_point_topic').value, 10)

        self.bridge = None
        self.image_pub = None
        need_bridge = bool(self.image_topic) or bool(gp('publish_image').value)
        if need_bridge:
            from cv_bridge import CvBridge
            self.bridge = CvBridge()

        self.hands = mp.solutions.hands.Hands(
            max_num_hands=1,
            min_detection_confidence=float(gp('min_detection_confidence').value),
            min_tracking_confidence=float(gp('min_tracking_confidence').value),
        )
        self.drawer = mp.solutions.drawing_utils

        self.cap = None
        if self.image_topic:
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image
            self.create_subscription(
                Image, self.image_topic, self.image_callback, qos_profile_sensor_data)
            self.get_logger().info(f'画像トピック {self.image_topic} から読みます')
        else:
            source = gp('camera_url').value or int(gp('camera_index').value)
            self.cap = cv2.VideoCapture(source)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(gp('width').value))
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(gp('height').value))
            if not self.cap.isOpened():
                self.get_logger().error(
                    f'カメラ {source} を開けませんでした。ほかのプログラム（publisher.py や '
                    f'v4l2_camera など）がカメラを使っていないか確認してください')
            else:
                self.get_logger().info(f'カメラ {source} を開きました')
            if gp('publish_image').value:
                from sensor_msgs.msg import Image
                self.image_pub = self.create_publisher(Image, gp('image_out_topic').value, 10)

        # 状態表示用
        self.frames = 0
        self.fps = 0.0
        self.fps_t = time.time()
        self.counts = {'hand': 0, 'color': 0}

    # ------------------------------------------------------------ 入力
    def run(self):
        self.get_logger().info('vision_hub 起動。ウィンドウで q を押すと終了')
        if self.cap is None:
            while rclpy.ok() and not self.quit_requested:
                rclpy.spin_once(self, timeout_sec=0.1)
        else:
            while rclpy.ok() and self.cap.isOpened() and not self.quit_requested:
                ok, frame = self.cap.read()
                if not ok:
                    rclpy.spin_once(self, timeout_sec=0.01)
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

    # ------------------------------------------------------------ 1 フレームの処理
    def process(self, frame):
        if self.mirror:
            frame = cv2.flip(frame, 1)
        h, w = frame.shape[:2]
        view = frame.copy()

        # ---- 手
        results = self.hands.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        hand_box = None
        if results.multi_hand_landmarks:
            lm_set = results.multi_hand_landmarks[0]
            lm = lm_set.landmark
            self.publish_hand(lm, w, h)
            hand_box = self.hand_box(lm, w, h)
            self.drawer.draw_landmarks(view, lm_set, mp.solutions.hands.HAND_CONNECTIONS)
            self.counts['hand'] += 1
        elif self.target_pub is not None:
            self.target_pub.publish(Point(x=-1.0, y=-1.0, z=-1.0))  # 手が無い（渡辺さんの約束）

        # ---- 色（手のまわりは外す）
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        exclude = np.full((h, w), 255, dtype=np.uint8)
        if hand_box is not None:
            x0, y0, x1, y1 = hand_box
            exclude[y0:y1, x0:x1] = 0
            cv2.rectangle(view, (x0, y0), (x1, y1), (0, 255, 0), 1)
        red = self.find_blob(hsv, RED_RANGES, exclude)
        blue = self.find_blob(hsv, BLUE_RANGES, exclude)
        best = None
        if red and (not blue or red[2] >= blue[2]):
            best = (red, 1.0, 'RED', (0, 0, 255))
        elif blue:
            best = (blue, 2.0, 'BLUE', (255, 0, 0))
        for blob, name, bgr in ((red, 'RED', (0, 0, 255)), (blue, 'BLUE', (255, 0, 0))):
            if blob:
                bx, by, bw, bh = blob[3]
                cv2.rectangle(view, (bx, by), (bx + bw, by + bh), bgr, 2)
                cv2.putText(view, f'{name} {int(blob[2])}', (bx, max(15, by - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, bgr, 2)
        if best is not None:
            (cx, cy, _area, _rect), color_id, _name, _bgr = best
            self.color_pub.publish(Point(x=cx / w, y=cy / h, z=color_id))
            self.counts['color'] += 1

        # ---- 状態表示
        self.frames += 1
        now = time.time()
        if now - self.fps_t >= 1.0:
            self.fps = self.frames / (now - self.fps_t)
            self.frames = 0
            self.fps_t = now
        status = (f'fps {self.fps:4.1f}  HAND: {"yes" if hand_box else "no "}  '
                  f'COLOR: {best[2] if best else "none"}')
        cv2.putText(view, status, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(view, status, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        if self.show_window:
            cv2.imshow('vision_hub (hand + color)', view)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                self.quit_requested = True

    def publish_hand(self, lm, w, h):
        msg = Point()
        msg.x = float(sum(lm[i].x for i in PALM) / len(PALM))
        msg.y = float(sum(lm[i].y for i in PALM) / len(PALM))
        dx = (lm[WRIST].x - lm[MIDDLE_FINGER_MCP].x) * w / h
        dy = lm[WRIST].y - lm[MIDDLE_FINGER_MCP].y
        msg.z = float(math.hypot(dx, dy))
        self.hand_pub.publish(msg)
        if self.target_pub is not None:
            tip = lm[INDEX_FINGER_TIP]
            self.target_pub.publish(Point(x=float(tip.x), y=float(tip.y), z=float(tip.z)))

    def hand_box(self, lm, w, h):
        xs = [p.x * w for p in lm]
        ys = [p.y * h for p in lm]
        mx = (max(xs) - min(xs)) * self.hand_margin
        my = (max(ys) - min(ys)) * self.hand_margin
        x0 = int(max(0, min(xs) - mx))
        x1 = int(min(w, max(xs) + mx))
        y0 = int(max(0, min(ys) - my))
        y1 = int(min(h, max(ys) + my))
        return x0, y0, x1, y1

    def find_blob(self, hsv, ranges, exclude):
        mask = None
        for lo, hi in ranges:
            m = cv2.inRange(hsv, np.array(lo), np.array(hi))
            mask = m if mask is None else cv2.bitwise_or(mask, m)
        mask = cv2.bitwise_and(mask, exclude)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        c = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(c)
        if area < self.min_area:
            return None
        x, y, bw, bh = cv2.boundingRect(c)
        return (x + bw / 2.0, y + bh / 2.0, area, (x, y, bw, bh))


def main(args=None):
    rclpy.init(args=args)
    node = VisionHub()
    try:
        node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
