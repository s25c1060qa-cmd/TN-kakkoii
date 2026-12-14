# SPDX-FileCopyrightText: 2026 Taisei Yamazaki, Kota Takeguchi
# SPDX-License-Identifier: Apache-2.0

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Point
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class ColorDetectorPublisher(Node):
    def __init__(self):
        super().__init__('color_detector_publisher')
        # カラー専用のトピック名に配信
        self.publisher_ = self.create_publisher(Point, '/target_color_point', 10)
        self.bridge = CvBridge()

        # RealSenseからのカラー画像と深度画像を購読（遅延防止のためSensorData QoSを使用）
        self.sub_color = self.create_subscription(
            Image, '/camera/camera/color/image_raw', self.color_callback, qos_profile_sensor_data
        )
        self.sub_depth = self.create_subscription(
            Image, '/camera/camera/aligned_depth_to_color/image_raw', self.depth_callback, qos_profile_sensor_data
        )

        self.latest_depth_img = None
        self.received_first_color = False

        self.get_logger().info('Color Detector (Red & Yellow) 起動: 画像受信を待機中...')

    def depth_callback(self, msg):
        try:
            self.latest_depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f'Depth変換エラー: {e}')

    def get_depth_at_pixel(self, px, py, frame_w, frame_h):
        if self.latest_depth_img is None:
            return 0.0
        ix, iy = int(px), int(py)
        if 0 <= ix < frame_w and 0 <= iy < frame_h:
            depth_mm = self.latest_depth_img[iy, ix]
            return float(depth_mm) / 1000.0
        return 0.0

    def detect_color(self, frame, mask, color_name, box_color):
        # 輪郭（かたまり）を抽出
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None

        # 一番大きい面積のかたまりを取得
        largest_contour = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest_contour)

        # 小さすぎるノイズ（面積500ピクセル未満）は無視
        if area < 500:
            return None

        # 物体を囲む四角形と中心座標を計算
        x, y, w, h = cv2.boundingRect(largest_contour)
        cx = x + w / 2.0
        cy = y + h / 2.0

        frame_h, frame_w, _ = frame.shape
        depth_m = self.get_depth_at_pixel(cx, cy, frame_w, frame_h)

        # 画面に四角い枠・色名・面積・実距離を描画
        cv2.rectangle(frame, (x, y), (x + w, y + h), box_color, 2)
        depth_txt = f' {depth_m:.2f}m' if depth_m > 0 else ''
        cv2.putText(frame, f'{color_name} ({int(area)}){depth_txt}', (x, y - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, box_color, 2)

        # 画面サイズで割って 0.0 ~ 1.0 の正規化座標に変換して返す
        return (cx / frame_w, cy / frame_h, area, depth_m)

    def color_callback(self, msg):
        if not self.received_first_color:
            self.get_logger().info('★ RealSenseカラー画像を受信しました！画面を開きます。')
            self.received_first_color = True

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Color変換エラー: {e}')
            return

        # BGRからHSV色空間に変換（照明の明るさ変化に強くするため）
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # --- 1. 赤色の範囲指定（HSVでは赤が0付近と180付近の2箇所に分かれる） ---
        lower_red1 = np.array([0, 120, 70])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([170, 120, 70])
        upper_red2 = np.array([180, 255, 255])
        mask_red = cv2.bitwise_or(
            cv2.inRange(hsv, lower_red1, upper_red1),
            cv2.inRange(hsv, lower_red2, upper_red2)
        )

        # --- 2. 黄色の範囲指定（Hue: 20〜35） ---
        lower_yellow = np.array([20, 100, 100])
        upper_yellow = np.array([35, 255, 255])
        mask_yellow = cv2.inRange(hsv, lower_yellow, upper_yellow)

        # それぞれの色を検出（OpenCVはBGR順なので黄色は (0, 255, 255)）
        red_result = self.detect_color(frame, mask_red, 'RED', (0, 0, 255))
        yellow_result = self.detect_color(frame, mask_yellow, 'YELLOW', (0, 255, 255))

        # 検出した座標をROS 2トピックに送信（両方映っている場合は大きい方を優先）
        target = None
        color_id = 0.0  # 1.0 = 赤, 2.0 = 黄色

        if red_result and yellow_result:
            if red_result[2] >= yellow_result[2]:
                target, color_id = red_result, 1.0
            else:
                target, color_id = yellow_result, 2.0
        elif red_result:
            target, color_id = red_result, 1.0
        elif yellow_result:
            target, color_id = yellow_result, 2.0

        if target is not None:
            msg_out = Point()
            msg_out.x = float(target[0])
            msg_out.y = float(target[1])
            msg_out.z = color_id  # 1.0 = 赤, 2.0 = 黄色
            self.publisher_.publish(msg_out)

        cv2.imshow('Red & Yellow Detector', frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetectorPublisher()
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
