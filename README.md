# TN-kakkoii：人の手の動きに応じたブロック配置ロボット

**千葉工業大学 未来ロボティクス学科 ロボット設計製作論実習3 ― チーム「かっこいいチーム名」**

CRANE-X7 と MediaPipe / OpenCV を連携させ、**ブロックの色**と**人の手の位置**に応じてブロックを動かす ROS 2 パッケージ群です。

- **赤ブロック（危険物）**：手から**遠ざける**
- **青ブロック（必要なもの）**：手に**近づける**

## デモ
https://youtu.be/6AZgOsS_1hM?si=zbWL-YxNKhXolIwM


## 概要

人と同じ空間で作業するロボットが増え、人の位置や動きに合わせた動作が求められています。
本プロジェクトでは、色によるブロック仕分けに加えて **人間の手の位置・侵入方向** を判断条件に取り入れ、状況に応じてブロックを配置するシステムを開発しています。

### 主な機能

- **ブロックの色識別**：OpenCV（HSV）で赤・青のブロックを識別し、色の番号を送信
- **手の認識**：MediaPipe Hands で人差し指の先端座標を検出し、ROS 2 トピックで送信
- **動作の分岐**：手が画面のどの方向（8方向）から来たかを判定し、色に応じて「逃げる／近づける」置き場所を決定
- **アーム制御**：MoveIt 2 で CRANE-X7 がブロックをピック＆プレース

## システム構成（統合版）

現在のメインは、`kakkoii_vision`（画像処理）と `kakkoii_ros`（判断＋アーム制御）の組み合わせです。
カメラ 1 台の映像を、色識別ノードと手の認識ノードの 2 つが同時に受け取ります。

```mermaid
flowchart LR
    cam["USBカメラ<br>(v4l2_camera)"]
    color["kakkoii_vision<br>color_mediapipe_publisher_realsense<br>赤・青の識別"]
    hand["kakkoii_vision<br>test_mediapipe_publisher_realsense<br>人差し指の検出"]
    main["kakkoii_ros<br>kakkoii<br>色と手の位置で分岐 → ピック＆プレース"]
    arm["CRANE-X7<br>(MoveIt 2)"]
    cam -- "/camera/camera/color/image_raw" --> color
    cam -- "/camera/camera/color/image_raw" --> hand
    color -- "/target_color_point<br>z = 1:赤 / 2:青" --> main
    hand -- "/target_point<br>x, y = 0.0〜1.0" --> main
    main --> arm
```

| トピック | 型 | 送信元 → 受信先 | 内容 |
|---|---|---|---|
| `/camera/camera/color/image_raw` | `sensor_msgs/msg/Image` | カメラ → 画像処理ノード | カメラ映像 |
| `/target_color_point` | `geometry_msgs/msg/Point` | 色識別 → `kakkoii` | `x`, `y`：ブロックの画像内座標（0.0〜1.0）、`z`：色（`1.0`=赤、`2.0`=青） |
| `/target_point` | `geometry_msgs/msg/Point` | 手の認識 → `kakkoii` | `x`, `y`：人差し指先端の画像内座標（0.0〜1.0、左上が原点）、`z`：深度 [m]（深度カメラ使用時のみ） |
| `/target_block_info` | `std_msgs/msg/Float32MultiArray` | ブロック認識 → （未接続） | `[x, y, 角度, 短辺の幅, 安定フラグ, 深度]` |

### パッケージ一覧

| パッケージ | 言語 | 役割 | 詳細 |
|---|---|---|---|
| `kakkoii_ros` | C++ | **統合版のメインプログラム**。色と手の位置を受け取り、置き場所を決めてピック＆プレースする | [README](./kakkoii_ros/README.md) |
| `kakkoii_vision` | Python | カメラ映像から色・手・ブロックを検出して送信する（受信確認用ノードも含む） | [README](./kakkoii_vision/README.md) |
| `kakkoii_hand_detector` | Python | カメラ映像から人差し指の先端を検出する | [README](./kakkoii_hand_detector/README.md) |
| `kakkoii_decision` | Python | 手の位置から置く位置を決める | [README](./kakkoii_decision/README.md) |
| `kakkoii_arm` | C++ | `/place_target` を受けてピック＆プレース | [README](./kakkoii_arm/README.md) |
| `kakkoii_escape` | C++ | 手からアームが逃げ回る `escape` ／手を追いかける `chase` | [README](./kakkoii_escape/README.md) |
| `kakkoii_bringup` | － | `kakkoii_arm` と `kakkoii_decision` をまとめて起動する launch と設定 | [README](./kakkoii_bringup/README.md) |

## 動作環境

| 項目 | 使用技術・機材 |
|---|---|
| OS | Ubuntu 24.04 LTS |
| ミドルウェア | ROS 2 Jazzy |
| ロボットアーム | CRANE-X7 |
| カメラ | USB Webカメラ（`v4l2_camera`）。Intel RealSense D435 にも対応 |
| 画像処理 | MediaPipe、OpenCV |
| 動作計画 | MoveIt 2 |
| シミュレーション | Gazebo |
| 可視化ツール | RViz2 |

## セットアップ

### 1. ROS 2 と CRANE-X7 のセットアップ

- **ROS 2**：各自で ROS 2 Jazzy をインストールしてください。
- **CRANE-X7 関連パッケージ**：[RT社公式リポジトリ](https://github.com/rt-net/crane_x7_ros/tree/ros2)からインストールできます。

```bash
source /opt/ros/jazzy/setup.bash

# ros2_ws は各自のワークスペース名に変更してください
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone -b jazzy https://github.com/rt-net/crane_x7_ros.git
git clone -b jazzy https://github.com/rt-net/crane_x7_description.git

rosdep install -r -y -i --from-paths .
cd ~/ros2_ws
colcon build --symlink-install
source ~/ros2_ws/install/setup.bash
```

### 2. 画像処理用のライブラリ・カメラパッケージ

MediaPipe / NumPy / OpenCV は、新しいバージョンだとエラーになるため、動作確認済みのバージョンを指定します。

```bash
sudo apt update
sudo apt install -y ros-jazzy-v4l2-camera python3-pil fonts-noto-cjk
pip install "mediapipe<0.10.30" "numpy<2" "opencv-contrib-python<4.11" --break-system-packages
```

### 3. このリポジトリのクローンとビルド

```bash
cd ~/ros2_ws/src
git clone https://github.com/s25c1060qa-cmd/TN-kakkoii.git

cd ~/ros2_ws
colcon build --symlink-install --packages-select kakkoii_ros kakkoii_vision
source ~/ros2_ws/install/setup.bash
```

`kakkoii_arm` / `kakkoii_decision` / `kakkoii_escape` なども使う場合は、次のようにビルドします。

```bash
colcon build --symlink-install --packages-up-to kakkoii_bringup kakkoii_hand_detector kakkoii_escape
```

## 使用方法（統合版）

ターミナルを開くたびに `source ~/ros2_ws/install/setup.bash` を実行してください。

### まとめて起動する（おすすめ）

ロボット・メインプログラム・カメラ・色識別・手の認識を、ターミナル 1 つでまとめて起動します。

- **Gazebo の場合**
  ```bash
  ros2 launch kakkoii_ros kakkoii_all.launch.py use_gazebo:=true
  ```
- **実機の場合**
  ```bash
  sudo chmod 666 /dev/ttyUSB0
  ros2 launch kakkoii_ros kakkoii_all.launch.py
  ```

ロボット側のコントローラの起動が終わると、自動でメインプログラムが起動します。
アームがホーム姿勢 → ピック位置の上空へ移動し、`Waiting for new target point data (/target_point)...` と出たら準備完了です。
色識別と手の認識のウィンドウも自動で開きます。終了するときは、ターミナルで `Ctrl+C` を 1 回押します。

必要に応じて、コマンドの後ろに次の引数を付けます。

| 引数 | 既定値 | 内容 |
|---|---|---|
| `use_gazebo` | `false` | `true`：Gazebo で動かす／`false`：実機で動かす |
| `camera` | `usb` | `usb`：USB カメラ／`realsense`：RealSense／`none`：カメラを起動しない |
| `video_device` | `/dev/video0` | USB カメラのデバイス名（`camera:=usb` のときだけ使う） |
| `port_name` | `/dev/ttyUSB0` | 実機をつないでいるポート（実機のときだけ使う） |
| `start_delay` | `3.0` | コントローラの起動後、メインプログラムを起動するまで待つ秒数 |

```bash
# 例：実機で、2 台目のカメラ（/dev/video2）を使う
ros2 launch kakkoii_ros kakkoii_all.launch.py video_device:=/dev/video2

# 例：Gazebo で、カメラをつながずに起動する
ros2 launch kakkoii_ros kakkoii_all.launch.py use_gazebo:=true camera:=none
```

アームの最初の動きが失敗する場合は、`start_delay:=5.0` のように待ち時間を長くしてください。

### 個別に起動する場合

動作確認などで 1 つずつ起動したいときは、ターミナルを分けて次の順に起動します。

#### 1. ロボットの起動（どちらか一方）

- **Gazebo の場合**
  ```bash
  ros2 launch crane_x7_gazebo crane_x7_with_table.launch.py
  ```
- **実機の場合**
  ```bash
  sudo chmod 666 /dev/ttyUSB0
  ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0
  ```

#### 2. メインプログラムの起動

```bash
# Gazebo の場合は use_sim_time:=true を付ける（実機では付けない）
ros2 launch kakkoii_ros kakkoii.launch.py use_sim_time:=true
```

アームがホーム姿勢 → ピック位置の上空へ移動し、`Waiting for new target point data (/target_point)...` と出たら準備完了です。

#### 3. カメラの起動

```bash
ros2 run v4l2_camera v4l2_camera_node --ros-args -r /image_raw:=/camera/camera/color/image_raw
```

2 台目のカメラ（例：`/dev/video2`）を使う場合は `-p video_device:="/dev/video2"` を追加します。

#### 4. 色識別と手の認識を起動（2 つとも起動）

```bash
# ターミナルA：ブロックの色識別
ros2 run kakkoii_vision color_mediapipe_publisher_realsense
```

```bash
# ターミナルB：手（人差し指）の認識
ros2 run kakkoii_vision finger_mediapipe_publisher_realsense
```

それぞれカメラのウィンドウが開きます。ウィンドウ上で `q` を押すと終了します。

#### 5. トピックの確認（任意）

```bash
ros2 run kakkoii_vision test_dual_receiver
```

### カメラなしで動作確認する場合

色と手の位置を手動で送れます。まとめて起動する場合は `camera:=none` を付けて起動し、個別に起動する場合は手順 3・4 を飛ばして、別のターミナルで次を実行します。

```bash
# 手が画面の左にある
ros2 topic pub --once /target_point geometry_msgs/msg/Point "{x: 0.1, y: 0.5, z: 0.0}"
# 赤ブロック（逃げる）として認識させる
ros2 topic pub --once /target_color_point geometry_msgs/msg/Point "{x: 0.5, y: 0.5, z: 1.0}"
```

青ブロック（近づける）を試すときは `z: 2.0` にします。

## 動作の詳細（統合版 `kakkoii`）

### 1 回の動作の流れ

1. `/target_point` で**手の位置**を受け取る
2. `/target_color_point` で**ブロックの色**を受け取る（赤＝逃げる、青＝近づける）
3. 画面中心から見た手の方向を **8 方向**（上・右上・右・右下・下・左下・左・左上）に分類
4. 色と方向から次の置き場所を決める
5. 今ブロックがある場所でつかみ（高さ 0.10 m）、上空（0.30 m）を通って次の場所に置く
6. 1 に戻る（置いた場所が次の「今の場所」になる）

### 置き場所（3×3 マス）

ブロックはアームの前の 3×3 マスのどこかに置かれます。最初は中央にあるものとします。

| | 左 (y = +0.13) | 中央 (y = 0.00) | 右 (y = −0.13) |
|---|---|---|---|
| **奥** (x = 0.35) | 左上 | 上 | 右上 |
| **中央** (x = 0.25) | 左 | **中央（初期位置）** | 右 |
| **手前** (x = 0.15) | 左下 | 下 | 右下 |

単位は m（ロボット基準）。

### 色ごとの動き

- **赤（逃げる）**：手が来た方向と**反対側**のマスへ動かす。すでに反対側の端にいる場合は、もう一方の端へ回り込む
- **青（近づける）**：手が来た方向のマスへ動かす。端より外には出ない

## ディレクトリ構成

```
TN-kakkoii/
├── README.md
├── LICENSE
├── how_to_start.md                  # 班員用の起動手順メモ
├── kakkoii_ros/                     # 統合版メインプログラム（C++）
│   ├── scripts/kakkoii.cpp          # 色＋手の位置で分岐してピック＆プレース
│   ├── scripts/kakkoii_chase.cpp    # 手を追いかける版（旧・青ブロック用）
│   ├── launch/kakkoii_all.launch.py # ロボット・カメラ・画像処理もまとめて起動
│   ├── launch/kakkoii.launch.py / kakkoii_chase.launch.py
│   ├── CMakeLists.txt / package.xml
│   ├── README.md
│   └── LICENSE
├── kakkoii_vision/                  # 画像処理（Python）
│   ├── kakkoii_vision/
│   │   ├── color_mediapipe_publisher_realsense.py   # 色識別 → /target_color_point
│   │   ├── test_mediapipe_publisher_realsense.py    # 手の認識 → /target_point
│   │   ├── block_mediapipe_publisher_realsense.py   # ブロック認識 → /target_block_info
│   │   ├── test_dual_receiver.py                    # 受信確認
│   │   └── ...（旧版・テスト用ノード）
│   ├── samples/
│   └── setup.py / package.xml / README.md
├── kakkoii_hand_detector/           # 手の認識
├── kakkoii_decision/                # 置く位置の判断
├── kakkoii_arm/                     # ピック＆プレース
├── kakkoii_escape/                  # 手から逃げる escape ／手を追いかける chase
└── kakkoii_bringup/                 # arm と decision をまとめて起動
```

## 開発状況

2026年12月14日時点（`main` ブランチ）の状況です。

| 作業内容 | 進捗 |
|---|---|
| 画像処理とアームの通信テスト、初期位置の設定 | ○ 完了 |
| MediaPipe による手の侵入検知 | ○ 完了 |
| Webカメラとの連携 | ○ 完了 |
| 手の位置による動作分岐（8方向） | ○ 完了 |
| ブロックの色識別（赤／青） | ○ 完了 |
| 色による分岐（赤は逃げる・青は近づける）の統合 | ○ 完了 |
| ブロックの形・向きの認識 | △ 進行中（アームとは未接続） |
| RealSense との連携 | △ 進行中 |
| 実機での動作調整 | △ 進行中 |

○：達成　△：進行中　×：未達成

## 今後の課題

- 実機での動作確認と、置き場所・高さの調整
- ブロック認識（`/target_block_info`）の結果をつかむ位置・向きに反映する
- `kakkoii_ros`（統合版）と `kakkoii_arm` / `kakkoii_decision` などの整理（どちらを最終版にするか）

## 開発メンバー

| メンバー | 担当 |
|---|---|
| 竹口昊汰 | Git・GitHubの管理、開発環境の構築、色識別 |
| 山崎大成 | MediaPipeによる手の認識プログラム、Webカメラ→RealSenseへのコード改変 |
| 米澤慧師 | ブロックの準備、発表資料作成、プログラムの改良・統合 |
| 渡辺蓮 | ロボットアームの動作制御、分岐プログラム |

## 参考

- [rt-net/crane_x7_ros](https://github.com/rt-net/crane_x7_ros/tree/ros2)（`crane_x7_examples` の `pick_and_place.cpp` を元に作成）
- S・N班 色付きブロック仕分けロボット（色識別の参考）
- [cigarette_dispenser_robot](https://github.com/2025-RobotDesign3-YFK/cigarette_dispenser_robot)（MediaPipe と CRANE-X7 の連携の参考）

## ライセンス・作者

© 2026 竹口昊汰, 山崎大成, 米澤慧師, 渡辺蓮

各ファイルの作者は、ファイル先頭の `SPDX-FileCopyrightText` に書いてあります。おもなファイルの担当は次のとおりです。

| ファイル | 作者 |
|---|---|
| `kakkoii_ros/scripts/kakkoii.cpp`、`kakkoii_ros/launch/kakkoii.launch.py`、`kakkoii_ros/CMakeLists.txt`、`kakkoii_ros/package.xml` | 渡辺蓮 (Ren Watanabe) |
| `kakkoii_ros/scripts/kakkoii_chase.cpp` | 米澤慧師 (Keishi Yonezawa)、渡辺蓮 (Ren Watanabe) |
| `kakkoii_ros/launch/kakkoii_chase.launch.py` | 米澤慧師 (Keishi Yonezawa) |
| `kakkoii_arm/src/pick_and_place_node.cpp` | 渡辺蓮 (Ren Watanabe)、米澤慧師 (Keishi Yonezawa) |
| `kakkoii_arm`（上記以外）、`kakkoii_bringup`、`kakkoii_decision`、`kakkoii_escape`、`kakkoii_hand_detector` | 米澤慧師 (Keishi Yonezawa) |
| `kakkoii_vision/kakkoii_vision/color_mediapipe_publisher_realsense.py`、`kakkoii_vision/kakkoii_vision/block_mediapipe_publisher_realsense.py` | 山崎大成 (Taisei Yamazaki)、竹口昊汰 (Kota Takeguchi) |
| `kakkoii_vision/kakkoii_vision/test_mediapipe_publisher_realsense.py`、`kakkoii_vision/kakkoii_vision/test_dual_receiver.py` | 山崎大成 (Taisei Yamazaki) |
| `kakkoii_vision/kakkoii_vision/gomi/mediapipe_arm_controller.py`、`kakkoii_vision/kakkoii_vision/gomi/mediapipe_brock_arm_controller.py`、`kakkoii_vision/kakkoii_vision/gomi/test_mediapipe_publisher.py` | 山崎大成 (Taisei Yamazaki) |
| `kakkoii_vision/kakkoii_vision/gomi/block_shape_detector.py`、`kakkoii_vision/kakkoii_vision/gomi/color_detector_publisher.py` | 竹口昊汰 (Kota Takeguchi) |

このリポジトリは [Apache License 2.0](./LICENSE) のもとで公開されています。

本リポジトリは、RT Corporation が公開する [crane_x7_ros](https://github.com/rt-net/crane_x7_ros/tree/ros2) の以下のファイルを改変したコードを含みます（Copyright 2020 RT Corporation, Apache License 2.0）。

- [pick_and_place.cpp](https://github.com/rt-net/crane_x7_ros/blob/ros2/crane_x7_examples/src/pick_and_place.cpp) → `kakkoii_ros/scripts/`、`kakkoii_arm/src/`、`kakkoii_escape/src/`、`kakkoii_escape/include/kakkoii_escape/arm_common.hpp`
- [example.launch.py](https://github.com/rt-net/crane_x7_ros/blob/ros2/crane_x7_examples/launch/example.launch.py) → `kakkoii_ros/launch/`、`kakkoii_arm/launch/`、`kakkoii_escape/launch/`

実行時に使用する RT Corporation の [crane_x7_description](https://github.com/rt-net/crane_x7_description) は NON-COMMERCIAL LICENSE で公開されています。本リポジトリには含まれていません。
