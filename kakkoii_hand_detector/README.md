# kakkoii_hand_detector

カメラ映像から MediaPipe Hands で人差し指の先端（ランドマーク8）を検出し、画像上の座標を配信します。
CRANE-X7 には依存しないので、手の位置を使う他のロボットでもそのまま使えます。

## ノード

`hand_detector`

## 入出力トピック

| 種類 | トピック名 | 型 | 内容 |
|---|---|---|---|
| Publish | `/target_point` | `geometry_msgs/msg/Point` | 人差し指先端の座標。`x`, `y` は画像内の正規化座標（0.0〜1.0、左上が原点）、`z` は MediaPipe の相対深度 |
| Publish | `/hand_state` | `geometry_msgs/msg/Point` | 手のひらの中心と大きさ。`x`, `y` は画像内の正規化座標、`z` は手首〜中指の付け根の長さ ÷ 画像の高さ（手がカメラに近いほど大きい）。`kakkoii_escape` が使う |

手が映っていないときは何も配信しません。

## パラメータ

| 名前 | 既定値 | 内容 |
|---|---|---|
| `camera_index` | `0` | 使うカメラの番号（`ls /dev/video*` で確認） |
| `output_topic` | `/target_point` | 配信先トピック |
| `hand_state_topic` | `/hand_state` | 手のひらの中心と大きさの配信先 |
| `min_detection_confidence` | `0.7` | 検出のしきい値 |
| `min_tracking_confidence` | `0.7` | 追跡のしきい値 |
| `show_window` | `true` | カメラ映像のウィンドウを表示するか |

## 依存

MediaPipe・NumPy・OpenCV はバージョンを指定して入れます（最新版の組み合わせではエラーになります）。

```bash
pip install "mediapipe<0.10.30" "numpy<2" "opencv-contrib-python<4.11" --break-system-packages
```

## 起動例

```bash
source ~/ros2_ws/install/setup.bash
ros2 run kakkoii_hand_detector hand_detector

# カメラ番号を変える場合
ros2 run kakkoii_hand_detector hand_detector --ros-args -p camera_index:=2
```

カメラのウィンドウで `q` を押すと終了します。

MediaPipe を venv に入れている場合は、`ros2 run` では venv の MediaPipe が見つからないため、次のように起動します。

```bash
source ~/ros2_ws/install/setup.bash
source ~/ros2_ws/env/bin/activate
python3 -m kakkoii_hand_detector.hand_detector_node
```

## ライセンス

© 2026 米澤慧師

このパッケージは [Apache License 2.0](./LICENSE) のもとで公開されています。
