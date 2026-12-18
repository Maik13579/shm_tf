# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Load the listener component into a multithreaded container.

from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare('shm_tf_ros'), 'config', 'listener.yaml']
    )
    components = Path(get_package_prefix('rclcpp_components')) / 'lib' / 'rclcpp_components'
    has_mt = (components / 'component_container_mt').is_file()
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_config),
        ComposableNodeContainer(
            name='shm_tf_container', namespace='', package='rclcpp_components',
            executable='component_container_mt' if has_mt else 'component_container',
            arguments=[] if has_mt else ['--executor-type', 'multi-threaded'],
            output='screen',
            composable_node_descriptions=[
                ComposableNode(
                    package='shm_tf_ros', plugin='shm_tf_ros::Listener',
                    name='shm_tf_listener',
                    parameters=[LaunchConfiguration('params_file')],
                ),
            ],
        ),
    ])
