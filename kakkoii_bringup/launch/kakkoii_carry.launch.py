"""統合デモ：1 台のカメラで手とブロックの色を判断し、色によって手が近づいたときの動きを変える.

カメラの映像を /camera/camera/color/image_raw に 1 本だけ流し、
手の認識（kakkoii_hand_detector）と色の認識（kakkoii_vision）が両方それを読む。

起動するもの
  - カメラ（camera 引数で選ぶ）
      v4l2      : スマホ（USB でつないで /dev/videoN として見えるもの）や Webカメラ → v4l2_camera_node
      direct    : hand_detector が camera_index / camera_url を直接開き、映像を配信する
      realsense : RealSense D435
  - kakkoii_hand_detector  手の認識 → /hand_state
  - kakkoii_vision の色認識 color_mediapipe_publisher_realsense → /block_color にリマップ
  - kakkoii_escape の carry 赤は手から逃げる・青は手を追いかける

例
  # 実機・スマホ（/dev/video0）
  ros2 launch kakkoii_bringup kakkoii_carry.launch.py video_device:=/dev/video0
  # 実機・設定ファイルを指定
  ros2 launch kakkoii_bringup kakkoii_carry.launch.py params_file:=$HOME/carry_real.yaml
  # Gazebo
  ros2 launch kakkoii_bringup kakkoii_carry.launch.py use_sim_time:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

IMAGE_TOPIC = '/camera/camera/color/image_raw'


def launch_setup(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        return arg(name).lower() == 'true'

    camera = arg('camera')
    use_sim_time = flag('use_sim_time')
    actions = []

    # ---- カメラ → IMAGE_TOPIC
    if camera == 'v4l2':
        actions.append(Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='camera',
            output='screen',
            parameters=[{
                'video_device': arg('video_device'),
                'image_size': [640, 480],
            }],
            remappings=[('/image_raw', IMAGE_TOPIC)],
        ))
    elif camera == 'realsense':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])),
            launch_arguments={'align_depth.enable': 'true'}.items(),
        ))

    # ---- 手の認識
    if flag('start_hand_detector'):
        if camera == 'direct':
            hand_params = {
                'camera_index': int(arg('camera_index')),
                'camera_url': arg('camera_url'),
                'publish_image': True,
                'image_out_topic': IMAGE_TOPIC,
            }
        else:
            hand_params = {'image_topic': IMAGE_TOPIC}
        hand_params['use_sim_time'] = use_sim_time
        actions.append(Node(
            package='kakkoii_hand_detector',
            executable='hand_detector',
            name='hand_detector',
            output='screen',
            parameters=[hand_params],
        ))

    # ---- ブロックの色の認識（同じ映像を読む。/target_point ではなく /block_color に出す）
    if flag('start_color_detector'):
        actions.append(Node(
            package='kakkoii_vision',
            executable='color_mediapipe_publisher_realsense',
            name='color_detector',
            output='screen',
            remappings=[('/target_point', '/block_color')],
        ))

    # ---- アーム（carry）
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('kakkoii_escape'), 'launch', 'carry.launch.py'])),
        launch_arguments={
            'use_sim_time': 'true' if use_sim_time else 'false',
            'params_file': LaunchConfiguration('params_file'),
        }.items(),
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', choices=['true', 'false'],
            description='Gazebo で動かすときは true にする'),
        DeclareLaunchArgument(
            'camera', default_value='v4l2', choices=['v4l2', 'direct', 'realsense', 'none'],
            description='v4l2: スマホ/Webカメラ（/dev/videoN）, direct: hand_detector が直接開く, '
                        'realsense: RealSense, none: カメラを起動しない'),
        DeclareLaunchArgument(
            'video_device', default_value='/dev/video0',
            description='camera:=v4l2 のときのデバイス（ls /dev/video* で確認）'),
        DeclareLaunchArgument(
            'camera_index', default_value='0', description='camera:=direct のときのカメラ番号'),
        DeclareLaunchArgument(
            'camera_url', default_value='',
            description='camera:=direct のときの映像 URL（指定すると camera_index より優先）'),
        DeclareLaunchArgument(
            'start_hand_detector', default_value='true', choices=['true', 'false'],
            description='MediaPipe を venv に入れている場合は false にして、手の認識を別ターミナルで起動する'),
        DeclareLaunchArgument(
            'start_color_detector', default_value='true', choices=['true', 'false'],
            description='色の認識を起動するか'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('kakkoii_escape'), 'config', 'carry.yaml']),
            description='carry のパラメータ yaml'),
        OpaqueFunction(function=launch_setup),
    ])
