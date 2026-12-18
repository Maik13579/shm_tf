# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Start a local listener and optionally relay the robot's transform rings."""

from pathlib import Path
import shutil
import subprocess

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _parameters(settings, prefix=''):
    """Flatten the listener settings and keep frame names such as 'on' as strings."""
    if not isinstance(settings, dict):
        raise ValueError(f'Expected a mapping at listener.{prefix}')
    result = {}
    for key, value in settings.items():
        name = prefix + str(key)
        if name == 'buffer.direct_writers' or name.startswith('buffer.direct_writers.'):
            raise ValueError('Remove listener.buffer.direct_writers and set direct: true '
                             'under relay.hosts.<host>.frames.<child> instead')
        if isinstance(value, dict):
            result.update(_parameters(value, name + '.'))
        elif isinstance(value, str):
            result[name] = ParameterValue(value, value_type=str)
        else:
            result[name] = value
    return result


def _start(context):
    config = str(Path(LaunchConfiguration('config').perform(context)).expanduser().resolve())
    host = LaunchConfiguration('host').perform(context)
    with open(config, encoding='utf-8') as stream:
        robot = yaml.safe_load(stream)
    if not isinstance(robot, dict) or 'relay' not in robot:
        raise ValueError('Expected a robot configuration with a relay section')
    params = _parameters(robot.get('listener', {}))
    actions = []
    if host:
        executable = shutil.which('shm_tf_relay', path=context.environment.get('PATH'))
        if not executable:
            raise RuntimeError('Cannot find shm_tf_relay. Source the workspace before launching.')
        command = [executable, '--config', config, '--host', host]
        # Ask the native parser for the same validated ownership mapping used
        # by the running relay. This command never opens sockets or shared memory.
        result = subprocess.run([*command, '--print-reservations'], capture_output=True,
                                text=True, env=context.environment, timeout=5)
        if result.returncode:
            raise RuntimeError(result.stderr.strip() or 'Invalid relay configuration')
        plan = yaml.safe_load(result.stdout)
        domain = int(context.environment.get('ROS_DOMAIN_ID') or 0)
        if plan.get('domain_id', domain) != domain:
            raise ValueError(f'{host}.domain_id must match ROS_DOMAIN_ID ({domain})')
        for key in ('shm_prefix', 'shm_namespace'):
            params[f'common.{key}'] = ParameterValue(plan[key], value_type=str)
        for child, parent in plan['direct_writers'].items():
            params[f'buffer.direct_writers.{child}'] = ParameterValue(parent, value_type=str)
        for queue, settings in plan.get('transform_writers', {}).items():
            root = f'buffer.transform_writers.{queue}'
            if any(key == root or key.startswith(root + '.') for key in params):
                raise ValueError(f'Queue {queue} already configured in listener.buffer.transform_writers')
            params.update(_parameters(settings, root + '.'))
        actions.append(ExecuteProcess(cmd=command, output='screen'))

    if IfCondition(LaunchConfiguration('use_composition')).evaluate(context):
        components = Path(get_package_prefix('rclcpp_components')) / 'lib' / 'rclcpp_components'
        has_mt = (components / 'component_container_mt').is_file()
        listener = ComposableNodeContainer(
            name='shm_tf_container', namespace='', package='rclcpp_components',
            executable='component_container_mt' if has_mt else 'component_container',
            arguments=[] if has_mt else ['--executor-type', 'multi-threaded'],
            output='screen',
            composable_node_descriptions=[
                ComposableNode(package='shm_tf_ros', plugin='shm_tf_ros::Listener',
                               name='shm_tf_listener', parameters=[params]),
            ],
        )
    else:
        listener = Node(package='shm_tf_ros', executable='shm_tf_listener',
                        parameters=[params], output='screen')
    return [listener, *actions]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', description='Path to the shared robot YAML file'),
        DeclareLaunchArgument('host', default_value='',
                              description='Local host name. Omit for a listener alone.'),
        DeclareLaunchArgument('use_composition', default_value='false',
                              description='Load the listener into a component container'),
        OpaqueFunction(function=_start),
    ])
