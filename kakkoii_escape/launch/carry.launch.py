"""統合ノード carry（赤は手から逃げる・青は手を追いかける）を起動する.

カメラ・手の認識・色の認識は kakkoii_bringup の kakkoii_carry.launch.py でまとめて起動できる。
"""
from crane_x7_description.robot_description_loader import RobotDescriptionLoader
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='false', choices=['true', 'false'],
        description='Gazebo で動かすときは true にする')
    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution(
            [FindPackageShare('kakkoii_escape'), 'config', 'carry.yaml']),
        description='ピック位置・色の決め方などのパラメータ yaml')

    description_loader = RobotDescriptionLoader()
    moveit_config = MoveItConfigsBuilder('crane_x7').to_moveit_configs()
    moveit_config.robot_description = {
        'robot_description': description_loader.load(),
    }

    carry_node = Node(
        package='kakkoii_escape',
        executable='carry',
        name='carry',
        output='screen',
        parameters=[moveit_config.to_dict(), LaunchConfiguration('params_file')],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_params_file,
        SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
        carry_node,
    ])
