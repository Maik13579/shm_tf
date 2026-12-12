# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Exercise Python TF2 using only the stock ROS imports.

import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
import tf2_ros
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


def main():
    assert tf2_ros.Buffer is Buffer
    assert tf2_ros.TransformListener is TransformListener
    rclpy.init()
    node = rclpy.create_node('tf2_shm_python_test')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    buffer = Buffer()
    try:
        listener = TransformListener(buffer, node, spin_thread=True)
        assert not list(node.subscriptions)
        assert not hasattr(listener, 'dedicated_listener_thread')
        if hasattr(tf2_ros, 'StaticTransformListener'):
            static_listener = tf2_ros.StaticTransformListener(buffer, node)
            assert not list(node.subscriptions)
            static_listener.unregister()

        assert buffer.lookup_transform(
            'world', 'sensor', Time(seconds=3), Duration(seconds=1)
        ).transform.translation.x == 34
        pending = buffer.wait_for_transform_async('world', 'sensor', Time(seconds=4))
        assert not pending.done()
        print('python waiting for timestamp 4', flush=True)
        executor.spin_until_future_complete(pending, timeout_sec=4)
        assert pending.done()
        assert pending.result().transform.translation.x == 44

        cancelled = buffer.wait_for_transform_async('world', 'sensor', Time(seconds=5))
        cancelled.cancel()
        assert cancelled.cancelled()
        listener.unregister()
        assert not list(node.subscriptions)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
    print('python shared-memory checks passed', flush=True)


if __name__ == '__main__':
    main()
