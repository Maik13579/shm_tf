# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Start the standalone listener with its parameter file.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare('tf2_shm_ros'), 'config', 'listener.yaml']
    )
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_config),
        Node(package='tf2_shm_ros', executable='tf2_shm_listener',
             parameters=[LaunchConfiguration('params_file')], output='screen'),
    ])
