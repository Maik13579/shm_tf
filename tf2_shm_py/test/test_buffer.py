# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Verify Python lookups against an independent native writer.

import asyncio
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import os
import signal
from pathlib import Path
from select import select
import subprocess
import sys
import threading
import time

from ament_index_python.packages import get_package_prefix
import numpy as np
import pytest

from tf2_shm import Buffer, Cancellation, Status, TransformError, ring_size_bytes


def test_native_clients_read_independent_listener(monkeypatch):
    domain_id = 68
    monkeypatch.setenv('ROS_DOMAIN_ID', str(domain_id))
    prefix = Path(get_package_prefix('tf2_shm_ros')) / 'lib' / 'tf2_shm_ros'
    namespace = f'python_{os.getpid()}_{time.monotonic_ns()}'
    buffer = Buffer(shm_namespace=namespace)
    assert 'rclpy' not in sys.modules
    with pytest.raises(TransformError) as unavailable:
        buffer.lookup_matrix('fixed', 'robot/source', 20)
    assert unavailable.value.status == Status.LISTENER_UNAVAILABLE
    with subprocess.Popen(
        [os.environ['TF2_SHM_TEST_WRITER'], namespace],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
    ) as writer:
        try:
            assert writer.stdout.readline().strip() == 'ready'

            def mapped_rings():
                return [line for line in Path('/proc/self/maps').read_text().splitlines()
                        if namespace in line and '_frame_' in line]

            assert buffer.frame_topology() == {
                'fixed': None, 'mount': 'fixed', 'robot/source': 'mount', 'target': 'fixed',
            }
            assert buffer.frame_topology(include_types=True) == {
                'fixed': (None, None), 'mount': ('fixed', True),
                'robot/source': ('mount', False), 'target': ('fixed', False),
            }
            summary = buffer.buffer_info()
            assert (summary.known_frames, summary.max_frames) == (4, 16)
            assert (summary.dynamic_frames, summary.static_frames) == (2, 1)
            assert summary.instance_id and summary.reserved_shm_bytes > summary.published_ring_bytes > 0
            assert buffer.frame_info('fixed').capacity == 0
            assert not mapped_rings()
            history = buffer.frame_info('robot/source')
            assert (history.parent, history.is_static, history.retained_samples) == ('mount', False, 2)
            assert (history.oldest_ns, history.newest_ns) == (10, 30)
            assert summary.published_ring_bytes == 2 * ring_size_bytes(history.capacity) + ring_size_bytes(1)
            with pytest.raises(ValueError, match='power of two'):
                ring_size_bytes(3)
            assert len(mapped_rings()) == 1
            with Buffer(shm_namespace=namespace) as shared:
                assert shared.frame_info('robot/source') == history
                assert len(mapped_rings()) == 1
            with Buffer(shm_namespace=namespace, use_shared_backend=False) as isolated:
                assert isolated.frame_info('robot/source') == history
                assert len(mapped_rings()) == 2
            with pytest.raises(TransformError) as unknown:
                buffer.frame_info('other')
            assert unknown.value.status == Status.UNKNOWN_FRAME
            stamp, position, _ = buffer.lookup_pose('fixed', 'robot/source', 0, return_timestamp=True)
            assert stamp == 30
            np.testing.assert_allclose(position, [34, 0, 0])
            stamp, position, _ = buffer.lookup_pose_full(
                'target', 25, 'robot/source', 15, 'fixed', return_timestamp=True,
            )
            assert stamp == 25
            np.testing.assert_allclose(position, [-31, 0, 0])
            assert buffer.frame_chain('target', 'robot/source', 20) == [
                'robot/source', 'mount', 'fixed', 'target',
            ]
            assert buffer.discovery_name == f'/tf2_shm_{domain_id}_{namespace}_discovery'
            failure = buffer.inspect_lookup('fixed', 'robot/source', 5)
            assert failure.status == Status.PAST
            assert (failure.current_parent, failure.child) == ('mount', 'robot/source')
            assert (failure.requested_ns, failure.oldest_ns, failure.newest_ns) == (5, 10, 30)
            assert buffer.lookup_matrix('fixed', 'robot/source', 20)[0, 3] == 24
            with Buffer(domain_id=0, shm_namespace=namespace) as other_domain:
                assert not other_domain.can_transform('fixed', 'robot/source', 20)
            with monkeypatch.context() as environment:
                environment.setenv('ROS_DOMAIN_ID', 'invalid')
                with pytest.raises(ValueError, match='ROS_DOMAIN_ID'):
                    Buffer(shm_namespace=namespace)
                with Buffer(domain_id=domain_id, shm_namespace=namespace) as explicit:
                    assert explicit.can_transform('fixed', 'robot/source', 20)
            assert buffer.can_transform_full('target', 25, 'robot/source', 15, 'fixed')
            np.testing.assert_allclose(
                buffer.lookup_pose_full('target', 25, 'robot/source', 15, 'fixed')[0],
                [-31, 0, 0],
            )
            times = np.array([10, 15, 20, 30], dtype=np.int64)
            points = np.zeros((4, 3), dtype=np.float64)
            source = buffer.get_frame_id('robot/source')
            np.testing.assert_allclose(
                buffer.lookup_matrices('fixed', source, times)[:, 0, 3], [14, 19, 24, 34]
            )
            np.testing.assert_allclose(
                buffer.lookup_matrices_full('target', 25, source, times, 'fixed')[:, 0, 3],
                [-36, -31, -26, -16],
            )
            np.testing.assert_allclose(
                buffer.transform_points_full('target', 25, source, points, times, 'fixed')[:, 0],
                [-36, -31, -26, -16],
            )
            with pytest.raises(TransformError) as past:
                buffer.lookup_matrix('fixed', source, 5)
            assert past.value.status == Status.PAST

            def advance():
                time.sleep(0.03)
                writer.stdin.write('advance\n')
                writer.stdin.flush()

            update = threading.Thread(target=advance)
            update.start()
            try:
                assert buffer.lookup_matrix('fixed', source, 40, timeout=1.0)[0, 3] == 44
            finally:
                update.join()

            stdout = subprocess.check_output([
                str(prefix / 'tf2_shm_echo'), 'fixed', 'robot/source', '20', str(domain_id),
                namespace,
            ], timeout=5, text=True)
            assert stdout.split()[:2] == ['20', '24']
            assert 'rclpy' not in sys.modules

            from tf2_shm.ros import Buffer as RosBuffer
            with RosBuffer(shm_namespace=namespace, use_shared_backend=False) as ros:
                stamped = ros.lookup_transform_full('target', 25, 'robot/source', 15, 'fixed')
                assert stamped.transform.translation.x == -31
                assert stamped.header.stamp.nanosec == 25
        finally:
            buffer.close()
            writer.stdin.write('stop\n')
            writer.stdin.flush()


def test_ros_buffer_async_and_introspection():
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import InvalidArgumentException, TimeoutException
    from tf2_shm.ros import Buffer as RosBuffer

    namespace = f'python_async_{os.getpid()}_{time.monotonic_ns()}'
    with subprocess.Popen(
        [os.environ['TF2_SHM_TEST_WRITER'], namespace],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
    ) as writer, RosBuffer(shm_namespace=namespace) as buffer:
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


def test_wait_for_graph_change_from_an_independent_writer():
    namespace = f'python_graph_{os.getpid()}_{time.monotonic_ns()}'
    with Buffer(shm_namespace=namespace) as buffer:
        assert buffer.wait_for_graph_change() is None
        with subprocess.Popen(
            [os.environ['TF2_SHM_TEST_WRITER'], namespace],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
        ) as writer:
            try:
                assert writer.stdout.readline().strip() == 'ready'
                version = buffer.wait_for_graph_change(timeout=1)
                assert version is not None
                assert buffer.wait_for_graph_change(version, timeout=0.01) is None

                with ThreadPoolExecutor(max_workers=1) as pool:
                    changed = pool.submit(buffer.wait_for_graph_change, version, 1)
                    writer.stdin.write('add_frame\n')
                    writer.stdin.flush()
                    new_version = changed.result(timeout=2)
                    assert new_version.instance_id == version.instance_id
                    assert new_version.revision > version.revision
                    assert buffer.frame_topology()['robot/camera'] == 'mount'

                    cancel = Cancellation()
                    stopped = pool.submit(buffer.wait_for_graph_change, new_version, 1,
                                          cancellation=cancel)
                    cancel.cancel()
                    with pytest.raises(TransformError) as error:
                        stopped.result(timeout=2)
                    assert error.value.status == Status.CANCELLED
            finally:
                writer.stdin.write('stop\n')
                writer.stdin.flush()


@pytest.mark.parametrize('listener_running', [False, True])
@pytest.mark.parametrize('operation', ['lookup', 'graph', 'watch'])
def test_ctrl_c_interrupts_synchronous_wait(listener_running, operation):
    namespace = f'python_sigint_{os.getpid()}_{time.monotonic_ns()}'
    writer = None
    if listener_running:
        writer = subprocess.Popen([os.environ['TF2_SHM_TEST_WRITER'], namespace],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    code = """
import sys
from tf2_shm import Buffer
with Buffer(shm_namespace=sys.argv[1]) as buffer:
    version = buffer.wait_for_graph_change() if sys.argv[2] == 'graph' else None
    poses = buffer.watch_pose('fixed', 'missing') if sys.argv[2] == 'watch' else None
    print('waiting', flush=True)
    try:
        if sys.argv[2] == 'graph':
            buffer.wait_for_graph_change(version, timeout=5.0)
        elif poses is not None:
            next(poses)
        else:
            buffer.lookup_matrix('fixed', 'robot/source', 50, timeout=5.0)
    except KeyboardInterrupt:
        sys.exit(0)
    sys.exit(1)
"""
    try:
        if writer is not None:
            assert writer.stdout.readline().strip() == 'ready'
        with subprocess.Popen([sys.executable, '-c', code, namespace, operation],
                              stdout=subprocess.PIPE, text=True) as process:
            try:
                assert process.stdout.readline().strip() == 'waiting'
                time.sleep(0.1)
                process.send_signal(signal.SIGINT)
                assert process.wait(timeout=2) == 0
            finally:
                if process.poll() is None:
                    process.kill()
    finally:
        if writer is not None:
            writer.communicate('stop\n', timeout=2)


def test_watch_pose_yields_updates_from_an_independent_writer():
    namespace = f'python_watch_{os.getpid()}_{time.monotonic_ns()}'
    with subprocess.Popen(
        [os.environ['TF2_SHM_TEST_WRITER'], namespace],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
    ) as writer, Buffer(shm_namespace=namespace) as buffer:
        try:
            assert writer.stdout.readline().strip() == 'ready'
            poses = buffer.watch_pose('fixed', 'robot/source')
            with ThreadPoolExecutor(max_workers=1) as pool:
                try:
                    stamp, position, _ = pool.submit(next, poses).result(timeout=2)
                    assert (stamp, position[0]) == (30, 34)
                    pending = pool.submit(next, poses)
                    writer.stdin.write('advance\n')
                    writer.stdin.flush()
                    stamp, position, _ = pending.result(timeout=2)
                    assert (stamp, position[0]) == (40, 44)
                finally:
                    buffer.close()
        finally:
            writer.communicate('stop\n', timeout=2)


def test_native_buffer_reconnects_after_graceful_writer_exit():
    namespace = f'python_restart_{os.getpid()}_{time.monotonic_ns()}'
    domain_id = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    shm = Path('/dev/shm')
    base = f'tf2_shm_{domain_id}_{namespace}'
    discovery = shm / f'{base}_discovery'
    first_instance = first_inode = old_source = None
    with Buffer(domain_id=domain_id, shm_namespace=namespace) as buffer:
        for generation in range(2):
            with subprocess.Popen(
                [os.environ['TF2_SHM_TEST_WRITER'], namespace],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
            ) as writer:
                try:
                    assert select([writer.stdout], [], [], 3)[0]
                    assert writer.stdout.readline().strip() == 'ready'
                    instance = buffer.buffer_info().instance_id
                    registry = shm / f'{base}_{instance:016x}_registry'
                    assert registry.exists()
                    assert buffer.lookup_matrix('fixed', 'robot/source', 0)[0, 3] == 34
                    if generation == 0:
                        first_instance = instance
                        first_inode = discovery.stat().st_ino
                        old_source = buffer.get_frame_id('robot/source')
                        buffer.prepare('fixed', old_source)
                    else:
                        assert instance != first_instance
                        assert discovery.stat().st_ino == first_inode
                        with pytest.raises(TransformError) as stale:
                            buffer.lookup_matrix('fixed', old_source, 0)
                        assert stale.value.status == Status.STALE_HANDLE
                finally:
                    try:
                        writer.communicate('stop\n', timeout=3)
                    except subprocess.TimeoutExpired:
                        writer.kill()
                        raise
                assert writer.returncode == 0
            assert not list(shm.glob(f'{base}_{instance:016x}_*'))
            with pytest.raises(TransformError) as offline:
                buffer.lookup_matrix('fixed', 'robot/source', 0)
            assert offline.value.status == Status.LISTENER_UNAVAILABLE


def test_concurrent_ros_close_removes_service_once_and_finishes_a_wait():
    import rclpy
    from rclpy.context import Context
    from rclpy.signals import SignalHandlerOptions
    from tf2_ros import LookupException

    from tf2_shm.ros import Buffer as RosBuffer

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
        node = rclpy.create_node('tf2_shm_close_test', context=context)
        stack.callback(node.destroy_node)
        blocking_node = BlockingNode(node)
        buffer = stack.enter_context(RosBuffer(node=blocking_node, shm_namespace=namespace))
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

    from tf2_shm.ros import Buffer as RosBuffer

    namespace = f'python_shutdown_{os.getpid()}_{time.monotonic_ns()}'
    with ExitStack() as stack:
        if listener_running:
            writer = stack.enter_context(subprocess.Popen(
                [os.environ['TF2_SHM_TEST_WRITER'], namespace],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
            ))
            stack.callback(writer.communicate, 'stop\n', timeout=2)
            assert writer.stdout.readline().strip() == 'ready'

        context = Context()
        rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(context.try_shutdown)
        node = rclpy.create_node('tf2_shm_shutdown_test', context=context)

        def destroy_live_node():
            if context.ok():
                node.destroy_node()

        stack.callback(destroy_live_node)
        buffer = stack.enter_context(RosBuffer(node=node, shm_namespace=namespace))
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
