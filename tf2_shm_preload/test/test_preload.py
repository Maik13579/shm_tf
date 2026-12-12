# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Verify interposition and subscription remaps in unmodified TF2 clients.

import os
from pathlib import Path
import signal
import subprocess
from contextlib import contextmanager
from tempfile import TemporaryFile
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.context import Context
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from ros2topic.api import get_topic_names_and_types
from tf2_msgs.msg import TFMessage


@contextmanager
def running(command, env=None):
    with TemporaryFile() as output:
        process = subprocess.Popen(command, env=env, stdout=output, stderr=subprocess.STDOUT)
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


def transform(child, parent, stamp, x):
    sample = TransformStamped()
    sample.header.frame_id = parent
    sample.header.stamp.sec = stamp
    sample.child_frame_id = child
    sample.transform.translation.x = float(x)
    sample.transform.rotation.w = 1.0
    return sample


def test_preloaded_clients_use_shared_memory_without_subscribing_to_live_topics():
    namespace = f'preload_{os.getpid()}_{time.monotonic_ns()}'
    prefix = 'preload_test'
    live = (f'/{namespace}/tf', f'/{namespace}/tf_static')
    unused = ('/_disabled/tf', '/_disabled/tf_static')
    listener = str(Path(get_package_prefix('tf2_shm_ros')) /
                   'lib/tf2_shm_ros/tf2_shm_listener')
    echo = str(Path(get_package_prefix('tf2_ros')) / 'lib/tf2_ros/tf2_echo')
    shim = str(Path(get_package_prefix('tf2_shm_preload')) / 'lib/libtf2_shm_preload.so')
    env = dict(os.environ, LD_PRELOAD=shim, TF2_SHM_NAMESPACE=namespace, TF2_SHM_PREFIX=prefix)
    context = Context()
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('tf2_shm_preload_test', context=context)
    try:
        dynamic = node.create_publisher(TFMessage, live[0], 10)
        static = node.create_publisher(
            TFMessage, live[1], QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        listener_args = [
            listener, '--ros-args', '-p', f'common.shm_namespace:={namespace}',
            '-p', f'common.shm_prefix:={prefix}', '-p', f'common.tf_topic:={live[0]}',
            '-p', f'common.tf_static_topic:={live[1]}', '-p', 'diagnostics.enabled:=false',
        ]
        with running(listener_args) as (writer, writer_output):
            until(lambda: dynamic.get_subscription_count() == static.get_subscription_count() == 1,
                  writer, writer_output)
            static.publish(TFMessage(transforms=[transform('mount', 'world', 1, 4)]))
            dynamic.publish(TFMessage(transforms=[
                transform('sensor', 'mount', 1, 10), transform('sensor', 'mount', 2, 20),
            ]))
            echo_args = [echo, 'world', 'sensor']
            with running(echo_args, env) as (echo_process, echo_output):
                def echo_received():
                    return (
                        all(node.count_subscribers(topic) == 1 for topic in live + unused)
                        and 'Translation: [24.000, 0.000, 0.000]' in echo_output()
                    )

                until(echo_received, echo_process, echo_output)
                assert all(node.count_publishers(topic) == 0 for topic in unused)
                visible_topics = dict(get_topic_names_and_types(node=node))
                all_topics = dict(get_topic_names_and_types(node=node, include_hidden_topics=True))
                assert set(live) <= visible_topics.keys()
                assert set(unused).isdisjoint(visible_topics)
                assert set(unused) <= all_topics.keys()

            with running([os.environ['TF2_SHM_PRELOAD_TEST_CLIENT']], env) as (client, output):
                until(lambda: 'waiting for timestamp 3' in output(), client, output)
                dynamic.publish(TFMessage(transforms=[transform('sensor', 'mount', 3, 30)]))
                until(lambda: 'async waiting for sensor2' in output(), client, output)
                dynamic.publish(TFMessage(transforms=[transform('sensor2', 'mount', 4, 40)]))
                for stamp in (5, 6):
                    marker = f'message filter waiting for timestamp {stamp}'
                    until(lambda: marker in output(), client, output)
                    dynamic.publish(TFMessage(transforms=[
                        transform('sensor', 'mount', stamp, stamp * 10),
                    ]))
                until(lambda: 'waiting for listener shutdown' in output(), client, output)
                writer.send_signal(signal.SIGINT)
                assert writer.wait(timeout=3) == 0, writer_output()
                until(lambda: 'waiting for listener restart' in output(), client, output)
                with running(listener_args) as (restarted, restarted_output):
                    until(lambda: dynamic.get_subscription_count() == 1,
                          restarted, restarted_output)
                    dynamic.publish(TFMessage(transforms=[
                        transform('sensor', 'world', 1, 101),
                    ]))
                    assert client.wait(timeout=5) == 0, output()
    finally:
        node.destroy_node()
        context.shutdown()
