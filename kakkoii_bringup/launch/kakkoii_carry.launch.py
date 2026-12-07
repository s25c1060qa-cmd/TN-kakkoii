"""統合デモ：1 台のカメラ（スマホ）で手とブロックの色を判断し、色によって手が近づいたときの動きを変える.

既定（vision:=hub）では、つなぎ役ノード vision_hub がカメラを 1 人で開き、
手 → /hand_state、色 → /block_color を出して carry に渡す。映像も /camera/camera/color/image_raw に
配信するので、チームの RealSense 用ノード（ブロックの位置・向きの認識など）も同じ映像で動かせる。

例
  # 実機・スマホ（/dev/video4）
  ros2 launch kakkoii_bringup kakkoii_carry.launch.py
  # 実機・遅く高い設定で
  ros2 launch kakkoii_bringup kakkoii_carry.launch.py params_file:=$HOME/carry_real.yaml
  # カメラ番号を変える / URL の映像を使う（WSL など）
  ros2 launch kakkoii_bringup kakkoii_carry.launch.py camera_index:=0
  ros2 launch kakkoii_bringup kakkoii_carry.launch.py camera_url:=http://172.21.80.1:8080/stream.mjpg
  # Gazebo
  ros2 launch kakkoii_bringup kakkoii_carry.launch.py use_sim_time:=true

vision:=separate にすると、前の方式（v4l2_camera＋hand_detector＋チームの色認識ノード）で動く。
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

    use_sim_time = flag('use_sim_time')
    actions = []

    if arg('vision') == 'hub':
        # ---- つなぎ役：カメラ 1 台で手と色を判断
        actions.append(Node(
            package='kakkoii_hand_detector',
            executable='vision_hub',
            name='vision_hub',
            output='screen',
            parameters=[{
                'camera_index': int(arg('camera_index')),
                'camera_url': arg('camera_url'),
                'image_topic': arg('image_topic'),
                'publish_image': True,
                'image_out_topic': IMAGE_TOPIC,
                'publish_target_point': flag('publish_target_point'),
                'mirror': flag('mirror'),
                'use_sim_time': use_sim_time,
            }],
        ))
    else:
        # ---- 前の方式：v4l2_camera → 手の認識・チームの色認識
        actions.append(Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='camera',
            output='screen',
            parameters=[{'video_device': f'/dev/video{arg("camera_index")}',
                         'image_size': [640, 480]}],
            remappings=[('/image_raw', IMAGE_TOPIC)],
        ))
        actions.append(Node(
            package='kakkoii_hand_detector',
            executable='hand_detector',
            name='hand_detector',
            output='screen',
            parameters=[{'image_topic': IMAGE_TOPIC, 'use_sim_time': use_sim_time}],
        ))
        actions.append(Node(
            package='kakkoii_vision',
            executable='color_mediapipe_publisher_realsense',
            name='color_detector',
            output='screen',
            remappings=[('/target_point', '/block_color')],
        ))

    # ---- チームのブロック認識（位置・向き → /target_block_info）も同じ映像で動かす場合
    if flag('start_block_detector'):
        actions.append(Node(
            package='kakkoii_vision',
            executable='block_mediapipe_publisher_realsense',
            name='block_detector',
            output='screen',
        ))

    # ---- アーム（carry）
    if flag('start_carry'):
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
            'vision', default_value='hub', choices=['hub', 'separate'],
            description='hub: vision_hub 1 つで手と色を判断 / separate: 前の方式'),
        DeclareLaunchArgument(
            'camera_index', default_value='4', description='カメラ番号（/dev/videoN の N。スマホは 4）'),
        DeclareLaunchArgument(
            'camera_url', default_value='', description='URL の映像を使う場合（camera_index より優先）'),
        DeclareLaunchArgument(
            'image_topic', default_value='',
            description='ROS の画像トピックを使う場合（RealSense など。指定するとカメラを開かない）'),
        DeclareLaunchArgument(
            'mirror', default_value='false', choices=['true', 'false'],
            description='映像を左右反転する'),
        DeclareLaunchArgument(
            'publish_target_point', default_value='false', choices=['true', 'false'],
            description='渡辺さんの kakkoii 用に /target_point（手が無いと -1）も出す'),
        DeclareLaunchArgument(
            'start_block_detector', default_value='false', choices=['true', 'false'],
            description='チームのブロック認識（/target_block_info）も起動する'),
        DeclareLaunchArgument(
            'start_carry', default_value='true', choices=['true', 'false'],
            description='false にするとカメラと認識だけ起動する（アームを動かさずに確認できる）'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('kakkoii_escape'), 'config', 'carry.yaml']),
            description='carry のパラメータ yaml'),
        OpaqueFunction(function=launch_setup),
    ])
