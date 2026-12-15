# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Run the installed launch file with separate shared-memory graphs on loopback."""

from contextlib import contextmanager
import os
from pathlib import Path
import signal
import subprocess
import time

from geometry_msgs.msg import TransformStamped
import pytest
import rclpy
from tf2_msgs.msg import TFMessage
from tf2_shm import Buffer, DirectRingWriter, EnqueueStatus, InsertStatus, TransformError, TransformWriter
import yaml


@pytest.fixture
def robot(tmp_path):
    name = f'relay_{os.getpid()}_{time.monotonic_ns()}'
    config = yaml.safe_load((Path(__file__).parents[1] / 'config/robot.yaml').read_text())
    config['listener']['common'].update(
        shm_prefix='dist_test', shm_namespace=name,
        tf_topic=f'/{name}/tf', tf_static_topic=f'/{name}/tf_static')
    config['relay']['port'] = 40000 + os.getpid() % 10000
    for i, (host, spec) in enumerate(config['relay']['hosts'].items(), 1):
        spec.update(address=f'127.0.0.{i}', shm_namespace=f'{name}_{host}')
    path = tmp_path / 'robot.yaml'
    path.write_text(yaml.safe_dump(config))
    return path, name


def command(path, *args):
    return ['ros2', 'launch', 'tf2_shm_ros', 'distributed.launch.py', f'config:={path}', *args]


@contextmanager
def launch(path, *args):
    process = subprocess.Popen(command(path, *args), start_new_session=True)
    try:
        yield
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        try:
            assert process.wait(timeout=8) in (0, 130)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
            raise


def test_reservations(robot):
    path, _ = robot
    expected = {
        'control': {'base_link': 'odom', 'imu_link': 'base_link', 'odom': 'map'},
        'navigation': {'base_link': 'odom'},
        'perception': {'base_link': 'odom', 'odom': 'map'},
    }
    for host, rings in expected.items():
        plan = subprocess.check_output(
            ['tf2_shm_relay', '--config', path, '--host', host, '--print-reservations'],
            text=True, timeout=5)
        assert yaml.safe_load(plan)['direct_writers'] == rings


def test_invalid_config_fails_before_launch(robot):
    path, _ = robot
    config = yaml.safe_load(path.read_text())

    def reject(host, message):
        path.write_text(yaml.safe_dump(config))
        result = subprocess.run(command(path, f'host:={host}'), text=True,
                                capture_output=True, timeout=8)
        assert result.returncode != 0
        assert message in result.stdout + result.stderr

    reject('unknown', 'Unknown host')
    control = config['relay']['hosts']['control']
    control['domain_id'] = int(os.environ.get('ROS_DOMAIN_ID') or 0) + 1
    reject('control', 'must match ROS_DOMAIN_ID')
    del control['domain_id']
    del control['frames']['base_link']['parent']
    reject('control', 'Missing parent for base_link')
    config['listener']['buffer']['direct_writers'] = {'base_link': 'odom'}
    reject('control', 'buffer.direct_writers')


def test_no_host_starts_listener_alone(robot):
    path, name = robot
    with launch(path), Buffer(shm_prefix='dist_test', shm_namespace=name) as reader:
        assert reader.wait_for_graph_change(timeout=8)
        assert reader.buffer_info().known_frames == 0


def test_listener_and_component_exchange_transforms(robot):
    path, name = robot
    config = yaml.safe_load(path.read_text())
    config['relay']['hosts']['control']['transform_writers'] = {
        'camera': {'child_prefixes': ['tag_'], 'queue_capacity': 16, 'ring_capacity': 8},
    }
    config['relay']['import_queue_capacity'] = 32
    path.write_text(yaml.safe_dump(config))
    local = dict(shm_prefix='dist_test', shm_namespace=f'{name}_control')
    remote = dict(shm_prefix='dist_test', shm_namespace=f'{name}_navigation')
    with launch(path, 'host:=control'), launch(path, 'host:=navigation', 'use_composition:=true'), \
            Buffer(**local) as control, Buffer(**remote) as navigation:
        assert control.wait_for_graph_change(timeout=10)
        assert navigation.wait_for_graph_change(timeout=10)
        assert control.frame_info('base_link').capacity == 2048
        assert navigation.frame_info('base_link').capacity == 2048
        with DirectRingWriter('odom', 'base_link', **local) as base, \
                DirectRingWriter('base_link', 'imu_link', **local) as imu:
            assert base.insert(10, (1, 0, 0), (0, 0, 0, 1)) == InsertStatus.ACCEPTED
            assert imu.insert(10, (2, 0, 0), (0, 0, 0, 1)) == InsertStatus.ACCEPTED
            assert navigation.can_transform('odom', 'base_link', 10, 6)
        with pytest.raises(TransformError):
            navigation.get_frame_id('imu_link')
        with TransformWriter('camera', **local) as camera:
            assert camera.try_enqueue_static(
                'base_link', 'tag_mount', (0, 0, 1), (0, 0, 0, 1)) == EnqueueStatus.QUEUED
            assert control.can_transform('base_link', 'tag_mount', 100, 1)
            for stamp, parent in enumerate(('front', 'rear'), 1):
                assert camera.try_enqueue(parent, 'tag_42', stamp, (1, 0, 0), (0, 0, 0, 1)) == EnqueueStatus.QUEUED
                assert navigation.can_transform(parent, 'tag_42', stamp, 6)
        assert control.frame_info('tag_42').capacity == 8
        assert navigation.can_transform('front', 'tag_42', 1)
        # The relay forwards the dynamic samples from this queue, not its static mount.
        with pytest.raises(TransformError):
            navigation.get_frame_id('tag_mount')

        # Both listeners see the topic. Only navigation accepts this child
        # through ROS, and control must get the sample from its relay.
        rclpy.init()
        node = rclpy.create_node('distributed_test')
        try:
            pub = node.create_publisher(TFMessage, f'/{name}/tf', 10)
            transform = TransformStamped()
            transform.header.frame_id = 'map'
            transform.child_frame_id = 'odom'
            transform.header.stamp.nanosec = 10
            transform.transform.translation.x = 3.0
            transform.transform.rotation.w = 1.0
            deadline = time.monotonic() + 6
            while not control.can_transform('map', 'base_link', 10):
                assert time.monotonic() < deadline
                pub.publish(TFMessage(transforms=[transform]))
                time.sleep(0.05)
            for reader in (control, navigation):
                assert reader.lookup_pose('map', 'base_link', 10)[0][0] == 4.0
        finally:
            node.destroy_node()
            rclpy.shutdown()
