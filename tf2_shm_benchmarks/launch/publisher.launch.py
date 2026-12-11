# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Start the synthetic TF publisher with adjustable workload settings.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('depth', default_value='8'),
        DeclareLaunchArgument('rate', default_value='100'),
        DeclareLaunchArgument('capacity', default_value='1024'),
        Node(package='tf2_shm_benchmarks', executable='tf2_shm_system',
             arguments=['publisher', LaunchConfiguration('depth'), LaunchConfiguration('rate'),
                        LaunchConfiguration('capacity')], output='screen'),
    ])
