# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Verify the ROS Python wrapper with an independent Python writer.

import asyncio
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

from ament_index_python.packages import get_package_prefix
import pytest

from shm_tf_ros_py import Buffer


def test_message_preserves_translation_and_xyzw_order():
    from shm_tf import GraphWriter, InsertStatus

    namespace = f'pose_{os.getpid()}_{time.monotonic_ns()}'
    with GraphWriter(shm_namespace=namespace, max_frames=16) as writer, \
            Buffer(shm_namespace=namespace) as buffer:
        translation = (1.25, -2.5, 3.75)
        rotation = tuple(x / 30**0.5 for x in (1, -2, 3, 4))
        result = writer.insert('map', 'sensor', 10, translation, rotation)
        assert result.status == InsertStatus.ACCEPTED
        message = buffer.lookup_transform('map', 'sensor', 10)
        t, q = message.transform.translation, message.transform.rotation
        assert (t.x, t.y, t.z) == pytest.approx(translation)
        assert (q.x, q.y, q.z, q.w) == pytest.approx(rotation)


def test_ros_buffer_async_and_introspection():
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import InvalidArgumentException, TimeoutException
    from shm_tf.ros import Buffer as CompatibleBuffer

    assert CompatibleBuffer is Buffer

    namespace = f'python_async_{os.getpid()}_{time.monotonic_ns()}'
    with subprocess.Popen(
        [sys.executable, os.environ['SHM_TF_TEST_WRITER'], namespace],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
    ) as writer, Buffer(shm_namespace=namespace) as buffer:
        try:
            assert writer.stdout.readline().strip() == 'ready'
            assert buffer.can_transform_core('fixed', 'robot/source', Time(nanoseconds=20))[0]
            assert buffer.get_latest_common_time('fixed', 'robot/source').nanoseconds == 30
            assert 'robot/source' in buffer.all_frames_as_yaml()
            assert buffer._chain('target', 25, 'robot/source', 20, 'fixed') == [
                'robot/source', 'mount', 'fixed', 'target',
            ]
            linear, angular = buffer.lookupVelocityCore('robot/source', 'fixed', 20, 1e-8)
            assert linear == pytest.approx((1e9, 0, 0))
            assert angular == pytest.approx((0, 0, 0))
            stamped = buffer.lookup_transform(
                'fixed', 'robot/source', Time(nanoseconds=20), Duration(seconds=0.1)
            )
            assert stamped.transform.translation.x == 24
            echo = Path(get_package_prefix('shm_tf_ros')) / 'lib/shm_tf_ros/shm_tf_echo'
            stdout = subprocess.check_output([
                str(echo), 'fixed', 'robot/source', '20', os.environ.get('ROS_DOMAIN_ID', '0'),
                namespace,
            ], timeout=5, text=True)
            assert stdout.split()[:2] == ['20', '24']
            # Inherited TF2 transform helpers pass message stamps to these lookup methods.
            header_time = Time(nanoseconds=20).to_msg()
            assert buffer.lookup_transform('fixed', 'robot/source', header_time) == stamped
            full = buffer.lookup_transform_full(
                'target', Time(nanoseconds=25).to_msg(), 'robot/source',
                Time(nanoseconds=15).to_msg(), 'fixed',
            )
            assert full.transform.translation.x == -31
            with pytest.raises(InvalidArgumentException):
                buffer.set_transform(None, 'external')

            completed = buffer.wait_for_transform_async('fixed', 'robot/source', 20)
            assert completed.done()
            assert completed.result().transform.translation.x == 24

            async def waiting():
                pending = [buffer.wait_for_transform_async('fixed', 'robot/source', 35)
                           for _ in range(32)]
                for future in pending[::2]:
                    assert future.cancel()
                waiting_full = buffer.wait_for_transform_full_async(
                    'target', Time(nanoseconds=25), 'robot/source', Time(nanoseconds=40),
                    'fixed', timeout=Duration(seconds=1.0),
                )
                assert not waiting_full.done()
                writer.stdin.write('advance\n')
                writer.stdin.flush()
                transform = await asyncio.wait_for(waiting_full, timeout=3)
                assert transform.transform.translation.x == -6
                results = await asyncio.wait_for(asyncio.gather(*pending[1::2]), timeout=2)
                assert all(message.transform.translation.x == 39 for message in results)

                with pytest.raises(TimeoutException):
                    await buffer.lookup_transform_async(
                        'fixed', 'robot/source', Time(nanoseconds=50), Duration(seconds=0.01)
                    )
                waiting = buffer.wait_for_transform_async('fixed', 'robot/source', 60)
                assert waiting.cancel()
                with pytest.raises(asyncio.CancelledError):
                    await waiting

            asyncio.run(waiting())
            buffer.clear()
            assert buffer.lookup_transform('fixed', 'robot/source', 20).transform.translation.x == 24
        finally:
            writer.stdin.write('stop\n')
            writer.stdin.flush()


def test_inline_cancel_callback_can_replace_the_wait(monkeypatch):
    monkeypatch.setattr('shm_tf_ros_py._MAX_PENDING', 1)
    namespace = f'python_inline_{os.getpid()}_{time.monotonic_ns()}'
    with Buffer(shm_namespace=namespace) as buffer:
        replacements = []

        def replace(_):
            replacements.append(buffer.wait_for_transform_async('map', 'sensor', 20, timeout=5.0))

        first = buffer.wait_for_transform_async('map', 'sensor', 10, timeout=5.0)
        first.add_done_callback(replace)
        first.cancel()
        assert len(replacements) == 1
        assert not replacements[0].done()
        replacements[0].cancel()
        assert replacements[0].cancelled()


def test_ros_cancel_frees_pending_slot_before_executor_spins(monkeypatch):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from shm_tf import GraphWriter, InsertStatus

    monkeypatch.setattr('shm_tf_ros_py._MAX_PENDING', 1)
    namespace = f'python_cancel_{os.getpid()}_{time.monotonic_ns()}'
    with ExitStack() as stack:
        context = Context()
        rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(context.try_shutdown)
        node = rclpy.create_node('shm_tf_cancel_test', context=context)
        stack.callback(node.destroy_node)
        executor = SingleThreadedExecutor(context=context)
        stack.callback(executor.shutdown)
        executor.add_node(node)
        writer = stack.enter_context(GraphWriter(shm_namespace=namespace, max_frames=16))
        buffer = stack.enter_context(Buffer(node=node, shm_namespace=namespace))

        callbacks = []
        first = buffer.wait_for_transform_async('map', 'sensor', 10, timeout=5.0)
        first.add_done_callback(callbacks.append)
        first.cancel()
        first.cancel()
        assert first.cancelled()
        second = buffer.wait_for_transform_async('map', 'sensor', 20, timeout=5.0)
        assert not second.done()
        second.add_done_callback(callbacks.append)
        assert not callbacks
        result = writer.insert('map', 'sensor', 20, (2, 0, 0), (0, 0, 0, 1))
        assert result.status == InsertStatus.ACCEPTED

        deadline = time.monotonic() + 3
        while len(callbacks) < 2 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        assert callbacks.count(first) == callbacks.count(second) == 1
        second.cancel()
        assert not second.cancelled()
        assert second.result().transform.translation.x == 2


def test_concurrent_ros_close_removes_service_once_and_finishes_a_wait():
    import rclpy
    from rclpy.context import Context
    from rclpy.signals import SignalHandlerOptions
    from tf2_ros import LookupException

    removing_service = threading.Event()
    release_service = threading.Event()
    finished_wait = threading.Event()

    class BlockingNode:
        def __init__(self, node):
            self.node = node
            self.removed = []

        def __getattr__(self, name):
            return getattr(self.node, name)

        def destroy_service(self, service):
            self.removed.append(service)
            removing_service.set()
            assert release_service.wait(3)
            return self.node.destroy_service(service)

    namespace = f'python_close_{os.getpid()}_{time.monotonic_ns()}'
    with ExitStack() as stack:
        context = Context()
        rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(context.try_shutdown)
        node = rclpy.create_node('shm_tf_close_test', context=context)
        stack.callback(node.destroy_node)
        blocking_node = BlockingNode(node)
        buffer = stack.enter_context(Buffer(node=blocking_node, shm_namespace=namespace))
        future = buffer.wait_for_transform_async('fixed', 'source', 1, timeout=5.0)
        future.add_done_callback(lambda _: finished_wait.set())
        assert not future.done()
        with ThreadPoolExecutor(max_workers=2) as pool:
            first = pool.submit(buffer.close)
            try:
                assert removing_service.wait(2)
                pool.submit(buffer.close).result(timeout=1)
                assert finished_wait.wait(1)
                with pytest.raises(LookupException, match='stopped'):
                    future.result()
            finally:
                release_service.set()
            first.result(timeout=2)
        assert blocking_node.removed == [buffer.srv]
        assert buffer.srv not in node.services


@pytest.mark.parametrize('listener_running', [False, True])
def test_ros_context_shutdown_wakes_sync_and_async_lookups(listener_running):
    import rclpy
    from rclpy.context import Context
    from rclpy.signals import SignalHandlerOptions
    from tf2_ros import LookupException

    namespace = f'python_shutdown_{os.getpid()}_{time.monotonic_ns()}'
    with ExitStack() as stack:
        if listener_running:
            writer = stack.enter_context(subprocess.Popen(
                [sys.executable, os.environ['SHM_TF_TEST_WRITER'], namespace],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
            ))
            stack.callback(writer.communicate, 'stop\n', timeout=2)
            assert writer.stdout.readline().strip() == 'ready'

        context = Context()
        rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(context.try_shutdown)
        node = rclpy.create_node('shm_tf_shutdown_test', context=context)

        def destroy_live_node():
            if context.ok():
                node.destroy_node()

        stack.callback(destroy_live_node)
        buffer = stack.enter_context(Buffer(node=node, shm_namespace=namespace))
        if listener_running:
            assert buffer.can_transform('fixed', 'robot/source', 20)

        ros_future = buffer.wait_for_transform_async('fixed', 'robot/source', 50, timeout=5.0)
        ros_finished = threading.Event()
        ros_future.add_done_callback(lambda future: ros_finished.set())
        sync_started = threading.Event()

        def sync_lookup():
            sync_started.set()
            return buffer.lookup_transform('fixed', 'robot/source', 50, timeout=5.0)

        async def shutdown_and_check():
            with ThreadPoolExecutor(max_workers=1) as pool:
                synchronous = pool.submit(sync_lookup)
                deferred = buffer.wait_for_transform_async(
                    'fixed', 'robot/source', 50, timeout=5.0,
                )
                assert sync_started.wait(2)
                assert not any(waiter.done() for waiter in (synchronous, deferred, ros_future))
                context.shutdown()
                with pytest.raises(LookupException, match='stopped'):
                    await asyncio.wait_for(deferred, timeout=2.0)
                with pytest.raises(LookupException, match='stopped'):
                    synchronous.result(timeout=2.0)
                assert ros_finished.wait(2)
                with pytest.raises(LookupException, match='stopped'):
                    ros_future.result()

        asyncio.run(shutdown_and_check())
