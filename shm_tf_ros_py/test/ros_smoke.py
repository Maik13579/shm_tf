#!/usr/bin/env python3
# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Check dynamic and static transforms across a simulated ROS clock rewind.

"""Exercise the actual ROS listener and loaded component with loopback DDS."""
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from composition_interfaces.srv import LoadNode
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage

from shm_tf import Buffer, DirectRingWriter, InsertStatus, Status, TransformError


def until(node, operation, limit=8.0):
    deadline = time.monotonic() + limit
    while not operation():
        if time.monotonic() >= deadline:
            raise TimeoutError('ROS smoke test did not reach the expected state')
        rclpy.spin_once(node, timeout_sec=0.03)


def stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def exercise(node, composed):
    namespace = f'smoke_{os.getpid()}_{int(composed)}'
    dynamic_topic = f'/{namespace}/tf'
    static_topic = f'/{namespace}/tf_static'
    diagnostics_topic = f'/{namespace}/diagnostics'
    graph = Buffer(domain_id=int(os.environ.get('ROS_DOMAIN_ID', '0')), shm_namespace=namespace)
    dynamic_tf = node.create_publisher(TFMessage, dynamic_topic, 100)
    static_tf = node.create_publisher(
        TFMessage, static_topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    )
    clock = node.create_publisher(
        Clock, '/clock', QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    )
    listener_second = None

    def observe_clock(message):
        nonlocal listener_second
        listener_second = message.header.stamp.sec

    diagnostics = node.create_subscription(DiagnosticArray, diagnostics_topic, observe_clock, 10)
    base = Path(get_package_prefix('shm_tf_ros')) / 'lib' / 'shm_tf_ros'
    parameters = {
        'common.shm_namespace': namespace,
        'common.tf_topic': dynamic_topic,
        'common.tf_static_topic': static_topic,
        'use_sim_time': True,
        'diagnostics.publish_rate': 20.0,
        'buffer.direct_writers.odom': 'world',
    }
    remap = f'/diagnostics:={diagnostics_topic}'
    container_name = f'{namespace}_container'
    if composed:
        components = Path(get_package_prefix('rclcpp_components')) / 'lib' / 'rclcpp_components'
        mt = components / 'component_container_mt'
        container = [mt] if mt.is_file() else [
            components / 'component_container', '--executor-type', 'multi-threaded']
        process = subprocess.Popen([*container, '--ros-args', '-r', f'__node:={container_name}'])
    else:
        arguments = [str(base / 'shm_tf_listener'), '--ros-args', '-r', remap]
        for name, value in parameters.items():
            arguments.extend(('-p', f'{name}:={value}'))
        process = subprocess.Popen(arguments)
    direct = None
    try:
        if composed:
            # Use this test's ROS context so component discovery follows the same RMW and domain.
            client = node.create_client(LoadNode, f'/{container_name}/_container/load_node')
            try:
                if not client.wait_for_service(timeout_sec=8):
                    raise TimeoutError('Component container did not expose its load service')
                request = LoadNode.Request(
                    package_name='shm_tf_ros', plugin_name='shm_tf_ros::Listener',
                    remap_rules=[remap],
                    parameters=[Parameter(name, value=value).to_parameter_msg()
                                for name, value in parameters.items()],
                )
                response = client.call_async(request)
                until(node, response.done)
                if not response.result().success:
                    raise RuntimeError(response.result().error_message)
            finally:
                node.destroy_client(client)

        def clock_tick(second):
            message = Clock()
            message.clock.sec = second
            clock.publish(message)

        def transform_at(stamp, parent, child, distance):
            transform = TransformStamped()
            transform.header.stamp.sec = stamp
            transform.header.frame_id = parent
            transform.child_frame_id = child
            transform.transform.translation.x = float(distance)
            transform.transform.rotation.w = 1.0
            return transform

        def send(publisher, stamp, parent, child, distance):
            publisher.publish(TFMessage(transforms=[transform_at(stamp, parent, child, distance)]))

        def synchronize_clock():
            clock_tick(100)
            return listener_second == 100

        until(node, synchronize_clock)
        direct = DirectRingWriter('world', 'odom', shm_namespace=namespace)
        # Send once so a later lookup proves the listener kept this transform.
        send(static_tf, 100, 'world', 'mount', 3)

        def populate():
            dynamic_tf.publish(TFMessage(transforms=[
                transform_at(100, 'world', 'odom', 999),
                transform_at(100, 'mount', 'laser', 8),
            ]))
            return graph.can_transform('world', 'laser', 100_000_000_000)

        until(node, populate)
        assert graph.lookup_matrix('world', 'laser', 100_000_000_000)[0, 3] == 11
        assert not graph.can_transform('world', 'odom', 100_000_000_000)
        assert direct.insert(100_000_000_000, (2, 0, 0), (0, 0, 0, 1)) == InsertStatus.ACCEPTED
        assert graph.lookup_matrix('world', 'odom', 100_000_000_000)[0, 3] == 2

        def reset():
            clock_tick(10)
            try:
                graph.lookup_matrix('world', 'laser', 100_000_000_000)
            except TransformError as error:
                return error.status == Status.EMPTY
            return False

        until(node, reset)
        assert graph.lookup_matrix('world', 'mount', 10_000_000_000)[0, 3] == 3
        assert not graph.can_transform('world', 'odom', 100_000_000_000)
        assert direct.insert(10_000_000_000, (3, 0, 0), (0, 0, 0, 1)) == InsertStatus.ACCEPTED

        # Observe the rejected packet in diagnostics before allowing new-epoch TF.
        late_rejected = False

        def observe_rejection(message):
            nonlocal late_rejected
            late_rejected = any(
                value.key == 'future_dated_sim_time' and int(value.value) > 0
                for item in message.status for value in item.values
            )

        rejection_sub = node.create_subscription(DiagnosticArray, diagnostics_topic, observe_rejection, 10)
        try:
            def delayed_sample_rejected():
                send(dynamic_tf, 101, 'mount', 'laser', 999)
                return late_rejected

            until(node, delayed_sample_rejected)
            assert not graph.can_transform('world', 'laser', 101_000_000_000)
        finally:
            node.destroy_subscription(rejection_sub)

        def new_time():
            send(dynamic_tf, 10, 'odom', 'laser', 4)
            return graph.can_transform('world', 'laser', 10_000_000_000)

        until(node, new_time)
        assert graph.lookup_matrix('world', 'laser', 10_000_000_000)[0, 3] == 7
        print(f'Validated {"component" if composed else "standalone"} listener and ROS clock reset')
    finally:
        if direct:
            direct.close()
        graph.close()
        node.destroy_subscription(diagnostics)
        node.destroy_publisher(dynamic_tf)
        node.destroy_publisher(static_tf)
        node.destroy_publisher(clock)
        stop(process)


def main():
    rclpy.init()
    node = rclpy.create_node('shm_tf_ros_smoke')
    try:
        exercise(node, composed=False)
        exercise(node, composed=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
