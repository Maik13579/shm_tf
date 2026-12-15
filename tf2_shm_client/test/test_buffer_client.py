# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Exercise the portable client without a listener or native packages."""

import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from tf2_ros import ExtrapolationException, LookupException, TimeoutException
from tf2_shm_client import BufferClient
from tf2_shm_interfaces.msg import BufferStatus
from tf2_shm_interfaces.srv import LookupTransform


def test_response_cancel_close_and_timeouts():
    rclpy.init()
    node = rclpy.create_node('test_python_service_client')

    def respond(request, response):
        if request.target_frame == 'past':
            response.status.code = BufferStatus.EXTRAPOLATION_ERROR
        response.transform.header.stamp = request.time
        return response

    node.create_service(LookupTransform, 'test_python_provider/lookup_transform', respond)
    try:
        with BufferClient(node, 'test_python_provider', response_margin=0.25) as client:
            assert client._clients[LookupTransform].wait_for_service(timeout_sec=3)
            assert not client.wait_for_server(0)
            cancelled = client.lookup_transform_async('map', 'base')
            cancelled.cancel()
            assert cancelled.cancelled()
            with pytest.raises(TimeoutException):
                client.lookup_transform('map', 'base')
            future = client.lookup_transform_async('map', 'base', Time(nanoseconds=42), Duration())
            rclpy.spin_until_future_complete(node, future, timeout_sec=2)
            assert future.result().header.stamp.nanosec == 42
            future = client.lookup_transform_async('past', 'base')
            # Rolling propagates the future's exception during spin. Older rclpy
            # versions surface it when reading the result.
            with pytest.raises(ExtrapolationException):
                rclpy.spin_until_future_complete(node, future, timeout_sec=2)
                future.result()
            assert future.done()

            async def read():
                transform = await client.lookup_transform_async('map', 'base', Time(nanoseconds=77))
                return transform.header.stamp.nanosec

            executor = SingleThreadedExecutor()
            executor.add_node(node)
            try:
                task = executor.create_task(read)
                executor.spin_until_future_complete(task, timeout_sec=2)
                assert task.done() and task.result() == 77
            finally:
                executor.remove_node(node)
                executor.shutdown()
            outstanding = client.lookup_transform_async('map', 'base')
        assert outstanding.cancelled()
        with pytest.raises(LookupException):
            client.lookup_transform('map', 'base')
    finally:
        node.destroy_node()
        rclpy.shutdown()
