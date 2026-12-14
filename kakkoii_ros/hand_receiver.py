# SPDX-FileCopyrightText: 2026 Keishi Yonezawa
# SPDX-License-Identifier: Apache-2.0

# WSL 側で動かす：Windows から届いた手の座標を /target_point に流す
# 使い方: python3 hand_receiver.py
import socket

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node

PORT = 5005


class HandReceiver(Node):
    def __init__(self):
        super().__init__('hand_receiver')
        self.pub = self.create_publisher(Point, '/target_point', 10)

    def serve(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(('0.0.0.0', PORT))
        server.listen(1)
        server.settimeout(1.0)
        self.get_logger().info(f'Windows からの接続を待っています（ポート {PORT}）')
        while rclpy.ok():
            try:
                conn, _ = server.accept()
            except socket.timeout:
                continue
            self.get_logger().info('Windows と接続しました')
            buf = b''
            with conn:
                while rclpy.ok():
                    data = conn.recv(1024)
                    if not data:
                        break
                    buf += data
                    while b'\n' in buf:
                        line, buf = buf.split(b'\n', 1)
                        try:
                            x, y = map(float, line.decode().split(','))
                        except ValueError:
                            continue
                        msg = Point()
                        msg.x, msg.y, msg.z = x, y, 0.0
                        self.pub.publish(msg)
            self.get_logger().info('接続が切れました。再接続を待っています')


def main():
    rclpy.init()
    node = HandReceiver()
    try:
        node.serve()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
