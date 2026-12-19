# kakkoii_vision

カメラ映像から「色(赤・黄の2種類)」「指（MediaPipe）」「ブロック」を検出し、ROS 2 トピックとして送信するパッケージです（受信・動作確認用のノードも含みます）。

## デモ

https://github.com/user-attachments/assets/500d9dcf-3de1-41a2-970f-4cded638cbf5

## 必要なライブラリ・フォント・カメラパッケージのインストール

ターミナルのどのディレクトリにいても実行できます。

* **USB カメラ配信パッケージ**（`ros-jazzy-v4l2-camera`）：USB Web カメラの映像を ROS 2 トピックとして配信するために使用します。
* **日本語表示用フォント・画像処理ツール**（`python3-pil` / `fonts-noto-cjk`）：カメラ映像に日本語を表示するために使用します。
* **MediaPipe / NumPy / OpenCV**（バージョン指定）：環境によるエラーや競合を防ぐため、動作が確認できているバージョンを指定して導入します。


```bash
sudo apt update
sudo apt install -y ros-jazzy-v4l2-camera python3-pil fonts-noto-cjk
pip install "mediapipe<0.10.30" "numpy<2" "opencv-contrib-python<4.11" --break-system-packages
```
## RealSenseのインストール

ターミナルのホームディレクトリで実行してください

```bash
sudo apt update
sudo apt install ros-jazzy-realsense2-camera ros-jazzy-cv-bridge
```


## ビルド方法

ワークスペース（`~/ros2_ws`）に移動して `kakkoii_vision` をビルドし、環境を読み込みます。

```bash
cd ~/ros2_ws
colcon build --packages-select kakkoii_vision
source ~/ros2_ws/install/setup.bash
```

## 起動方法

各ターミナルを開いたら、必要に応じて `source ~/ros2_ws/install/setup.bash` を読み込んでから実行してください。

### 1. カメラの起動（最初に1回だけ実行）

接続されているカメラを確認してから起動します。

#### カメラの確認方法
```bash
ls -l /dev/video*

#### 通常の起動（既定のカメラを使用）
ros2 run v4l2_camera v4l2_camera_node --ros-args -r /image_raw:=/camera/camera/color/image_raw
```

#### カメラを指定して起動する場合
2台目のカメラや別のデバイス（例：`/dev/video2`）を使う場合は、`-p video_device:=...` を付けて指定します。
```bash
ros2 run v4l2_camera v4l2_camera_node --ros-args -p video_device:="/dev/video2" -r /image_raw:=/camera/camera/color/image_raw
```
#### RealSenseで起動する場合
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
```
### 2. 送信（認識）ノードの起動

1台のカメラ映像を共有するため、用途に合わせてどれか1つを起動してください。

* **色識別**
  ```bash
  ros2 run kakkoii_vision color_mediapipe_publisher_realsense
  ```
* **指の追跡（MediaPipe）**
  ```bash
  ros2 run kakkoii_vision test_mediapipe_publisher_realsense
  ```
* **ブロック認識**
  ```bash
  ros2 run kakkoii_vision block_mediapipe_publisher_realsense
  ```

### 3. 受信側の起動・動作確認

```bash
ros2 run kakkoii_vision test_dual_receiver
```

## 環境競合・トラブル対策

* **仮想環境（`venv`）が有効になっている場合**：ターミナル左端に `(env)` や `(venv)` が出ていたら `deactivate` で解除してから `ros2 run` を実行してください。
* **ライブラリが競合している場合**：
  ```bash
  pip install --force-reinstall "mediapipe<0.10.30" "numpy<2" "opencv-contrib-python<4.11" --break-system-packages
  ```
* **`No executable found` やビルド不調が出る場合**：
  ```bash
  cd ~/ros2_ws
  rm -rf build/kakkoii_vision install/kakkoii_vision
  colcon build --packages-select kakkoii_vision
  source ~/ros2_ws/install/setup.bash
  ```
## ライセンス

© 2026 竹口昊汰, 山崎大成

このリポジトリは [Apache License 2.0](./LICENSE) のもとで公開されています。

本リポジトリは RT Corporation の [crane_x7_ros](https://github.com/rt-net/crane_x7_ros) / crane_x7_examples を改変したコードを含みます（Copyright 2020 RT Corporation, Apache License 2.0）。
