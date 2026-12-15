# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Start the local half of the two-PC example."""

from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    here = Path(__file__).resolve().parent
    host = LaunchConfiguration('host')
    distributed = PathJoinSubstitution([
        FindPackageShare('tf2_shm_ros'), 'launch', 'distributed.launch.py',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('host', choices=['control', 'navigation']),
        DeclareLaunchArgument('demo', default_value='false', choices=['true', 'false']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(distributed),
            launch_arguments={'config': str(here / 'robot.yaml'), 'host': host}.items(),
        ),
        Node(
            condition=IfCondition(PythonExpression(["'", host, "' == 'control'"])),
            package='tf2_shm_robot_state_publisher',
            executable='tf2_shm_robot_state_publisher',
            parameters=[{
                'robot_description': ParameterValue((here / 'rover.urdf').read_text(), value_type=str),
                'common.shm_namespace': 'rover',
                'ros.publish_dynamic': False,
            }],
            output='screen',
        ),
        Node(
            condition=IfCondition(PythonExpression(["'", host, "' == 'navigation'"])),
            package='tf2_shm_robot_localization', executable='ekf_node',
            name='ekf_filter_node', parameters=[str(here / 'ekf.yaml')], output='screen',
        ),
        ExecuteProcess(
            condition=IfCondition(LaunchConfiguration('demo')),
            cmd=[sys.executable, str(here / 'demo_inputs.py'), host], output='screen',
        ),
    ])
