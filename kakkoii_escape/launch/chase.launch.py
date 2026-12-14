# SPDX-FileCopyrightText: 2020 RT Corporation
# SPDX-FileCopyrightText: 2026 Keishi Yonezawa
# SPDX-License-Identifier: Apache-2.0

"""手を追いかけるノード（kakkoii_escape の chase）を起動する.

手の認識（kakkoii_hand_detector）は別のターミナルで起動する（README 参照）。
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
            [FindPackageShare('kakkoii_escape'), 'config', 'chase.yaml']),
        description='追いかける範囲などのパラメータ yaml')

    description_loader = RobotDescriptionLoader()
    moveit_config = MoveItConfigsBuilder('crane_x7').to_moveit_configs()
    moveit_config.robot_description = {
        'robot_description': description_loader.load(),
    }

    chase_node = Node(
        package='kakkoii_escape',
        executable='chase',
        name='chase',
        output='screen',
        parameters=[moveit_config.to_dict(), LaunchConfiguration('params_file')],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_params_file,
        SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
        chase_node,
    ])
