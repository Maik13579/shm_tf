# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Verify deferred TF lookups and shutdown in an unchanged Python TF2 client.

from contextlib import contextmanager
import os
from pathlib import Path
import signal
import subprocess
from tempfile import TemporaryFile
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
import pytest
import rclpy
from rclpy.context import Context
from rclpy.signals import SignalHandlerOptions
from tf2_msgs.msg import TFMessage


@contextmanager
def running(command, **options):
    with TemporaryFile() as output:
        process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT, **options)
        try:
            yield process, lambda: os.pread(output.fileno(), 16384, 0).decode()
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
                raise


def until(condition, process, output):
    deadline = time.monotonic() + 5.0
    while not condition():
        if process.poll() is not None or time.monotonic() >= deadline:
            raise AssertionError(f'Expected state unavailable for {process.args!r}\n{output()}')
        time.sleep(0.03)


def publish(publisher, stamp, x):
    sample = TransformStamped()
    sample.header.frame_id = 'world'
    sample.header.stamp.sec = stamp
    sample.child_frame_id = 'sensor'
    sample.transform.translation.x = float(x)
    sample.transform.rotation.w = 1.0
    publisher.publish(TFMessage(transforms=[sample]))


def client_command(mode, env, prefix, script):
    if mode == 'module':
        return ['tf2_shm_python', '-m', script.stem]

    package = 'tf2_shm_preload_fixture'
    index = prefix / 'share/ament_index/resource_index/packages'
    index.mkdir(parents=True)
    (index / package).touch()
    executable = prefix / 'lib' / package / 'python_client'
    executable.parent.mkdir(parents=True)
    executable.write_text('#!/usr/bin/env python3\n' + script.read_text())
    executable.chmod(0o755)
    env['AMENT_PREFIX_PATH'] = os.pathsep.join((str(prefix), env['AMENT_PREFIX_PATH']))
    if mode == 'run':
        return ['ros2', 'run', '--prefix', 'tf2_shm_python', package, executable.name]

    share = prefix / 'share' / package
    share.mkdir(parents=True)
    (share / 'reader.launch.py').write_text(
        'from launch import LaunchDescription\n'
        'from launch_ros.actions import Node\n\n'
        'def generate_launch_description():\n'
        f'    return LaunchDescription([Node(package={package!r},\n'
        f'                                   executable={executable.name!r},\n'
        '                                   prefix="tf2_shm_python", output="screen")])\n'
    )
    return ['ros2', 'launch', package, 'reader.launch.py']


@pytest.mark.parametrize('mode', ['module', 'run', 'launch'])
def test_python_launcher_routes_async_waits_to_shared_memory(mode, tmp_path):
    namespace = f'preload_py_{os.getpid()}_{time.monotonic_ns()}'
    prefix = 'preload_test'
    tf_topic = f'/{namespace}/tf'
    tf_static_topic = f'/{namespace}/tf_static'
    listener = str(Path(get_package_prefix('tf2_shm_ros')) /
                   'lib/tf2_shm_ros/tf2_shm_listener')
    script = Path(__file__).with_name('python_client.py')
    env = dict(os.environ, TF2_SHM_NAMESPACE=namespace, TF2_SHM_PREFIX=prefix)
    command = client_command(mode, env, tmp_path, script)
    context = Context()
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('tf2_shm_preload_py_publisher', context=context)
    try:
        publisher = node.create_publisher(TFMessage, tf_topic, 10)
        listener_args = [
            listener, '--ros-args', '-p', f'common.shm_namespace:={namespace}',
            '-p', f'common.shm_prefix:={prefix}', '-p', f'common.tf_topic:={tf_topic}',
            '-p', f'common.tf_static_topic:={tf_static_topic}', '-p', 'diagnostics.enabled:=false',
        ]
        with running(listener_args) as (writer, writer_output):
            until(lambda: publisher.get_subscription_count() == 1, writer, writer_output)
            publish(publisher, 3, 34)
            with running(command, cwd=script.parent, env=env) as (client, output):
                until(lambda: 'python waiting for timestamp 4' in output(), client, output)
                assert node.count_subscribers(tf_topic) == 1
                assert node.count_subscribers(tf_static_topic) == 1
                publish(publisher, 4, 44)
                assert client.wait(timeout=5) == 0, output()
                assert 'python shared-memory checks passed' in output(), output()
    finally:
        node.destroy_node()
        context.shutdown()
