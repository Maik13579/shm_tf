# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Exercise real deferred services through a paused, single-threaded provider."""

import os
import signal
import subprocess
from threading import Thread
import time

import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from tf2_ros import (
    ExtrapolationException, InvalidArgumentException, LookupException, TimeoutException,
    TransformException,
)
from tf2_shm import GraphWriter, InsertStatus
from tf2_shm_client import BufferClient


def insert(writer, stamp, x):
    result = writer.insert('map', 'base', stamp, (x, 0, 0), (0, 0, 0, 1))
    assert result.status == InsertStatus.ACCEPTED


@pytest.fixture
def provider():
    name = f'provider_{os.getpid()}_{time.monotonic_ns()}'
    command = [
        os.environ['TF2_SHM_PROVIDER'], '--ros-args', '-r', f'__node:={name}',
        '-p', f'common.shm_namespace:={name}', '-p', 'use_sim_time:=true',
        '-r', f'/clock:=/{name}/clock',
        '-p', 'requests.max_pending:=1', '-p', 'requests.max_timeout_seconds:=3.0',
    ]
    rclpy.init()
    node = rclpy.create_node('tf2_shm_test_client')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    process = subprocess.Popen(command)
    try:
        with BufferClient(node, name) as client:
            assert client.wait_for_server(8)
            worker = Thread(target=executor.spin)
            worker.start()
            try:
                yield client, dict(domain_id=node.context.get_domain_id(), shm_namespace=name)
            finally:
                executor.shutdown()
                worker.join()
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            assert process.wait(timeout=5) == 0
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise


def test_wait_while_serving_other_requests_and_restart(provider):
    client, options = provider
    with pytest.raises(LookupException):
        client.lookup_transform('map', 'base')
    with GraphWriter(**options) as writer:
        insert(writer, 10, 1)
        early, late = Time(nanoseconds=10), Time(nanoseconds=20)
        pending = client.wait_for_transform_full_async('base', late, 'base', early, 'map', 3)
        # A second missing lookup proves the first has claimed the only deferred slot.
        # Send probes on the same service to preserve the request order.
        with pytest.raises(TransformException, match='Too many'):
            client.lookup_transform_full('map', late, 'missing', early, 'map', timeout=0.1)
        assert client.can_transform('map', 'base', early, timeout=1)
        assert not pending.done()
        insert(writer, 20, 2)
        assert pending.wait().transform.translation.x == -1
        assert client.can_transform_full('base', late, 'base', early, 'map')
        assert client.lookup_transform_full(
            'base', late, 'base', early, 'map').header.stamp.nanosec == 20
        with pytest.raises(ExtrapolationException):
            client.lookup_transform('map', 'base', Time(nanoseconds=1))
    with GraphWriter(**options) as writer:
        insert(writer, 1, 7)
        assert client.lookup_transform('map', 'base', timeout=1).transform.translation.x == 7


def test_validation_and_steady_deadline(provider):
    client, options = provider
    with GraphWriter(**options) as writer:
        insert(writer, 10, 1)
        with pytest.raises(InvalidArgumentException):
            client.lookup_transform('/map', 'base')
        with pytest.raises(InvalidArgumentException):
            client.lookup_transform('map', 'base', timeout=4)
        start = time.monotonic()
        with pytest.raises(TimeoutException, match='[Tt]ime'):
            client.lookup_transform('map', 'base', Time(nanoseconds=11),
                                    timeout=Duration(nanoseconds=50000000))
        assert 0.035 <= time.monotonic() - start < 1.5
        assert not client.can_transform('map', 'base', Time(nanoseconds=11))
        cancelled = client.lookup_transform_async('map', 'missing', timeout=0.5)
        cancelled.cancel()
        assert cancelled.cancelled()
        assert client.lookup_transform('map', 'base').transform.translation.x == 1


def test_clock_rewind_interrupts_wait(provider):
    from rosgraph_msgs.msg import Clock

    client, options = provider
    clock = client._node.create_publisher(Clock, f"/{options['shm_namespace']}/clock", 10)
    deadline = time.monotonic() + 4
    while not clock.get_subscription_count():
        assert time.monotonic() < deadline
        time.sleep(0.01)
    pending = client.wait_for_transform_async('map', 'base', timeout=3)
    with pytest.raises(TransformException, match='Too many'):
        client.lookup_transform('map', 'missing', timeout=0.1)
    # Retry the pair until both clock messages reach the best-effort subscription.
    deadline = time.monotonic() + 2
    while not pending.done() and time.monotonic() < deadline:
        for second in (10, 5):
            clock.publish(Clock(clock=Time(seconds=second).to_msg()))
            time.sleep(0.02)
    assert pending.done()
    with pytest.raises(TransformException, match='clock reset'):
        pending.result()
