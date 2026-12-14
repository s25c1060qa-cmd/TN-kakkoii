# kakkoii_ros

**統合版のメインプログラム**です。ブロックの色と人の手の位置を受け取り、CRANE-X7 でブロックを「逃がす（赤）」または「近づける（青）」位置へピック＆プレースします。

## ノード

| 実行ファイル | ノード名 | 動き | 起動 |
|---|---|---|---|
| `kakkoii` | `pick_and_place` | 色で分岐：赤は手から逃げる／青は手に近づく | `ros2 launch kakkoii_ros kakkoii.launch.py` |
| `kakkoii_chase` | `pick_and_place_chase` | 手に近づく動きのみ（旧版） | `ros2 launch kakkoii_ros kakkoii_chase.launch.py` |

どちらもアームを使うので、同時に起動しないでください。

## 入力トピック（`kakkoii`）

| トピック | 型 | 内容 |
|---|---|---|
| `/target_color_point` | `geometry_msgs/msg/Point` | `z` に色の番号（`1.0`=赤、`2.0`=青）。`x`, `y` は使わない |
| `/target_point` | `geometry_msgs/msg/Point` | `x`, `y` に手の画像内座標（0.0〜1.0、左上が原点） |

送信元は `kakkoii_vision` の `color_mediapipe_publisher_realsense` と `test_mediapipe_publisher_realsense` です。

## 起動

```bash
# Gazebo の場合（実機では use_sim_time:=true を外す）
ros2 launch kakkoii_ros kakkoii.launch.py use_sim_time:=true
```

カメラなしで試す場合：

```bash
ros2 topic pub --once /target_point geometry_msgs/msg/Point "{x: 0.1, y: 0.5, z: 0.0}"
ros2 topic pub --once /target_color_point geometry_msgs/msg/Point "{x: 0.5, y: 0.5, z: 1.0}"
```

## しくみ

1. 手の位置 → 色の順に新しいデータを待つ
2. 手の座標を画面中心からの角度に直し、8 方向（45° ずつ）に分類する（`fing_place()`）
3. 3×3 マスの中で次の置き場所を決める
   - 赤：手と反対方向へ 2 マス分ずらし、範囲外なら端に収める（反対側の端を越えたときは逆の端へ回り込む）
   - 青：手の方向へ 2 マス分ずらし、端で止める
4. 今の場所でつかみ（高さ 0.10 m）、上空 0.30 m を通って次の場所に置く（`move_place()`）

| | 左 (y = +0.13) | 中央 (y = 0.00) | 右 (y = −0.13) |
|---|---|---|---|
| **奥** (x = 0.35) | 左上 | 上 | 右上 |
| **中央** (x = 0.25) | 左 | 中央（初期位置） | 右 |
| **手前** (x = 0.15) | 左下 | 下 | 右下 |

マスの座標や高さは `scripts/kakkoii.cpp` の `move_place()` に直接書かれています。

## 依存パッケージ

`rclcpp`, `moveit_ros_planning_interface`, `geometry_msgs`, `angles`, `tf2_geometry_msgs`, `crane_x7_description`

## ライセンス

© 2026 渡辺蓮, 米澤慧師

このパッケージは [Apache License 2.0](./LICENSE) のもとで公開されています。

本パッケージは、RT Corporation が公開する [crane_x7_ros](https://github.com/rt-net/crane_x7_ros/tree/ros2) の [pick_and_place.cpp](https://github.com/rt-net/crane_x7_ros/blob/ros2/crane_x7_examples/src/pick_and_place.cpp)（`scripts/`）と [example.launch.py](https://github.com/rt-net/crane_x7_ros/blob/ros2/crane_x7_examples/launch/example.launch.py)（`launch/`） を改変したコードを含みます（Copyright 2020 RT Corporation, Apache License 2.0）。
