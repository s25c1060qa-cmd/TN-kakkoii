# SPDX-FileCopyrightText: 2026 Keishi Yonezawa
# SPDX-License-Identifier: Apache-2.0

"""ロボット・メインプログラム・カメラ・画像処理を 1 つのターミナルでまとめて起動する.

今まで別々のターミナルで実行していた次の 5 つを、この launch 1 つで起動する。
  1. ロボット（Gazebo または 実機）
  2. メインプログラム（kakkoii_ros の kakkoii.launch.py）
  3. カメラ（USB カメラ または RealSense）
  4. ブロックの色識別（kakkoii_vision）
  5. 手の認識（kakkoii_vision）

使い方:
  # 実機（先に sudo chmod 666 /dev/ttyUSB0 を実行しておく）
  ros2 launch kakkoii_ros kakkoii_all.launch.py

  # Gazebo
  ros2 launch kakkoii_ros kakkoii_all.launch.py use_gazebo:=true

  # 2 台目のカメラを使う
  ros2 launch kakkoii_ros kakkoii_all.launch.py video_device:=/dev/video2

  # RealSense を使う
  ros2 launch kakkoii_ros kakkoii_all.launch.py camera:=realsense

  # カメラは別のターミナルで起動する（この launch では起動しない）
  ros2 launch kakkoii_ros kakkoii_all.launch.py camera:=none

終了するときは、このターミナルで Ctrl+C を 1 回押す（全部まとめて終了する）。
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import GroupAction
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.actions import RegisterEventHandler
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.conditions import UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# メインプログラムを起動する前に、起動が終わっていてほしいコントローラ
# （Gazebo・実機のどちらの launch でも同じ名前で起動される）
CONTROLLERS = (
    'joint_state_controller',
    'crane_x7_arm_controller',
    'crane_x7_gripper_controller',
)


def launch_file(package, file_name):
    """パッケージの launch ディレクトリにある launch ファイルを読み込む."""
    return PythonLaunchDescriptionSource(
        PathJoinSubstitution([FindPackageShare(package), 'launch', file_name])
    )


def start_after_controllers(actions):
    """コントローラが全部起動し終わったら actions を実行する.

    ロボット側の準備ができる前にメインプログラムを起動すると、
    最初の動き（ホーム姿勢への移動など）が失敗してしまう。
    そこで、コントローラを起動する spawner が正常終了したのを見てから起動する。
    """
    waiting = set(CONTROLLERS)

    def on_exit(event, context):
        # spawner 以外のプロセスが終了したときは何もしない
        if os.path.basename(event.cmd[0]) != 'spawner':
            return None
        finished = waiting.intersection(event.cmd)
        if not finished:
            return None

        name = ', '.join(sorted(finished))
        if event.returncode != 0:
            return [LogInfo(msg=(
                f'[kakkoii_all] コントローラ {name} の起動に失敗しました。'
                'メインプログラムは起動しません。Ctrl+C で止めて、'
                'ロボットの接続（実機なら /dev/ttyUSB0 の権限）を確認してください。'
            ))]

        waiting.difference_update(finished)
        if waiting:
            return None
        return actions

    return RegisterEventHandler(OnProcessExit(on_exit=on_exit))


def generate_launch_description():
    use_gazebo = LaunchConfiguration('use_gazebo')
    port_name = LaunchConfiguration('port_name')
    camera = LaunchConfiguration('camera')
    video_device = LaunchConfiguration('video_device')
    start_delay = LaunchConfiguration('start_delay')

    declare_use_gazebo = DeclareLaunchArgument(
        'use_gazebo',
        default_value='false',
        choices=['true', 'false'],
        description='true: Gazebo で動かす / false: 実機で動かす',
    )
    declare_port_name = DeclareLaunchArgument(
        'port_name',
        default_value='/dev/ttyUSB0',
        description='実機の CRANE-X7 をつないでいるポート（実機のときだけ使う）',
    )
    declare_camera = DeclareLaunchArgument(
        'camera',
        default_value='usb',
        choices=['usb', 'realsense', 'none'],
        description='usb: USB カメラ / realsense: RealSense / none: カメラは起動しない',
    )
    declare_video_device = DeclareLaunchArgument(
        'video_device',
        default_value='/dev/video0',
        description='USB カメラのデバイス名（camera:=usb のときだけ使う）',
    )
    declare_start_delay = DeclareLaunchArgument(
        'start_delay',
        default_value='3.0',
        description='コントローラの起動後、メインプログラムを起動するまで待つ秒数',
    )

    # ---- 1. ロボット（Gazebo か実機のどちらか一方） ----
    # GroupAction で囲むのは、読み込んだ launch の設定（use_sim_time など）が
    # カメラや画像処理のノードにまで効いてしまわないようにするため。
    gazebo = GroupAction(
        actions=[
            IncludeLaunchDescription(
                launch_file('crane_x7_gazebo', 'crane_x7_with_table.launch.py')
            ),
        ],
        condition=IfCondition(use_gazebo),
    )
    real_robot = GroupAction(
        actions=[
            IncludeLaunchDescription(
                launch_file('crane_x7_examples', 'demo.launch.py'),
                launch_arguments={'port_name': port_name}.items(),
            ),
        ],
        condition=UnlessCondition(use_gazebo),
    )

    # ---- 2. メインプログラム（コントローラの起動が終わってから起動する） ----
    main_program = IncludeLaunchDescription(
        launch_file('kakkoii_ros', 'kakkoii.launch.py'),
        # Gazebo のときだけシミュレーション時間を使う
        launch_arguments={'use_sim_time': use_gazebo}.items(),
    )
    start_main_program = start_after_controllers([
        LogInfo(msg='[kakkoii_all] コントローラの起動完了。メインプログラムを起動します。'),
        TimerAction(period=start_delay, actions=[main_program]),
    ])

    # ---- 3. カメラ ----
    usb_camera = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        output='screen',
        parameters=[{'video_device': video_device}],
        remappings=[('/image_raw', '/camera/camera/color/image_raw')],
        condition=IfCondition(EqualsSubstitution(camera, 'usb')),
    )
    realsense = GroupAction(
        actions=[
            IncludeLaunchDescription(
                launch_file('realsense2_camera', 'rs_launch.py'),
                launch_arguments={'align_depth.enable': 'true'}.items(),
            ),
        ],
        condition=IfCondition(EqualsSubstitution(camera, 'realsense')),
    )

    # ---- 4. ブロックの色識別 → /target_color_point ----
    color_detector = Node(
        package='kakkoii_vision',
        executable='color_mediapipe_publisher_realsense',
        output='screen',
    )

    # ---- 5. 手（人差し指）の認識 → /target_point ----
    hand_detector = Node(
        package='kakkoii_vision',
        executable='finger_mediapipe_publisher_realsense',
        output='screen',
    )

    return LaunchDescription([
        declare_use_gazebo,
        declare_port_name,
        declare_camera,
        declare_video_device,
        declare_start_delay,
        # コントローラの終了を見逃さないよう、ロボットより先に登録しておく
        start_main_program,
        gazebo,
        real_robot,
        usb_camera,
        realsense,
        color_detector,
        hand_detector,
    ])
