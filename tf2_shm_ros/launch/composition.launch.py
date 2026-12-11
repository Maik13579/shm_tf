# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Load the listener component into a multithreaded container.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare('tf2_shm_ros'), 'config', 'listener.yaml']
    )
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_config),
        ComposableNodeContainer(
            name='tf2_shm_container', namespace='', package='rclcpp_components',
            executable='component_container_mt', output='screen',
            composable_node_descriptions=[
                ComposableNode(
                    package='tf2_shm_ros', plugin='tf2_shm_ros::Listener',
                    name='tf2_shm_listener',
                    parameters=[LaunchConfiguration('params_file')],
                ),
            ],
        ),
    ])
