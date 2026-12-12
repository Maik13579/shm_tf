# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Provide the ROS Python buffer API over read-only native lookups.

"""ROS message, future, and TF2 compatibility for the shared-memory reader."""

import asyncio
import json
import threading
import weakref

from geometry_msgs.msg import TransformStamped
from rclpy.clock import Clock
from rclpy.task import Future
from rclpy.time import Time
from tf2_msgs.srv import FrameGraph
from tf2_ros import (
    BufferInterface, ConnectivityException, ExtrapolationException, InvalidArgumentException,
    LookupException, TimeoutException,
)

from . import Buffer as NativeBuffer
from . import Status, TransformError, _native, _ns, _timeout_ns, _validate_names

_EXCEPTIONS = {
    Status.DISCONNECTED: ConnectivityException,
    Status.CYCLE: ConnectivityException,
    Status.PAST: ExtrapolationException,
    Status.FUTURE: ExtrapolationException,
    Status.EMPTY: ExtrapolationException,
    Status.TIMEOUT: TimeoutException,
    Status.INVALID_ARGUMENT: InvalidArgumentException,
}
_RETRYABLE = {
    Status.UNKNOWN_FRAME, Status.DISCONNECTED, Status.EMPTY, Status.FUTURE,
    Status.BUSY, Status.LISTENER_UNAVAILABLE,
}
_MAX_PENDING = 128
_INFINITE_NS = (1 << 63) - 1


def _as_message(result, target_frame, source_frame):
    if result.status != Status.OK:
        raise _EXCEPTIONS.get(result.status, LookupException)(
            f'{_native.describe(result.status)} ({source_frame} -> {target_frame})'
        )
    translation, rotation = result.pose()
    message = TransformStamped()
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(
        result.timestamp, 1_000_000_000
    )
    message.header.frame_id = target_frame
    message.child_frame_id = source_frame
    t, r = message.transform.translation, message.transform.rotation
    t.x, t.y, t.z = map(float, translation)
    r.x, r.y, r.z, r.w = map(float, rotation)
    return message


def _message(operation, target, source):
    try:
        return _as_message(operation(), target, source)
    except TransformError as error:
        raise _EXCEPTIONS.get(error.status, LookupException)(str(error)) from error


class _RosFuture(Future):
    """Serialize external cancellation and native completion."""

    def __init__(self, executor):
        super().__init__(executor=executor)
        self._completion_lock = threading.RLock()

    def cancel(self):
        with self._completion_lock:
            return super().cancel()

    def complete(self, result, error):
        with self._completion_lock:
            _complete(self, result, error)


def _complete(future, result, error):
    if future.done() or future.cancelled():
        return
    if error is None:
        future.set_result(result)
    else:
        future.set_exception(error)


def _graph_service(reader, request, response):
    buffer = reader()
    response.frame_yaml = buffer.all_frames_as_yaml() if buffer is not None else '{}'
    return response


class Buffer(NativeBuffer, BufferInterface):
    """TF2-style Python reader. Ring history is configured at the listener."""

    def __init__(self, cache_time=None, node=None, **options):
        # Accept the TF2 constructor shape. The listener owns history retention.
        if node is not None and options.get('domain_id') is None:
            options['domain_id'] = node.context.get_domain_id()
        super().__init__(**options)
        BufferInterface.__init__(self)
        self.clock = node.get_clock() if node is not None else Clock()
        self._node = None
        self._pending_lock = threading.Lock()
        self._pending = {}
        self._workers = set()
        self._closed = False
        if node is not None:
            reader = weakref.ref(self)
            self.srv = node.create_service(
                FrameGraph, 'tf2_frames', lambda request, response: _graph_service(
                    reader, request, response
                )
            )
            self._attach_node(node)

    def _attach_node(self, node):
        """Associate the first node with deferred callbacks and context shutdown."""
        with self._pending_lock:
            if self._closed or self._node is not None:
                return
            self._node = node
        node.context.on_shutdown(self._stop_waits)
        if not node.context.ok():
            self._stop_waits()

    def _stop_waits(self):
        # Some rclpy versions invoke this under the context lock. Wake native
        # waiters here and leave ROS service cleanup to close().
        with self._pending_lock:
            self._closed = True
        super().close()

    def close(self):
        self._stop_waits()
        with self._pending_lock:
            node, self._node = self._node, None
            # A callback delivered on a worker may close its own buffer.
            workers = () if threading.current_thread() in self._workers else tuple(self._workers)
        for worker in workers:
            worker.join()
        if node is not None and hasattr(self, 'srv'):
            node.destroy_service(self.srv)

    def clear(self):
        """Clear local cached mappings. The next lookup reads the listener again."""
        self._native.clear_cache()

    def time_jump_callback(self, time_jump):
        self.clear()

    def set_transform(self, transform, authority):
        raise InvalidArgumentException('tf2_shm histories can only be updated by the listener')

    set_transform_static = set_transform

    def all_frames_as_string(self):
        return ''.join(f'Frame {frame} exists with parent {parent}.\n'
                       for frame, parent, *_ in self._native.frame_history() if parent)

    def all_frames_as_yaml(self):
        fields = {}
        for frame, parent, oldest, newest, count in self._native.frame_history():
            if not parent:
                continue
            duration = (newest - oldest) / 1e9
            fields[frame] = {
                'parent': parent, 'broadcaster': 'tf2_shm',
                'rate': (count - 1) / duration if duration > 0 else 0,
                'most_recent_transform': newest / 1e9, 'oldest_transform': oldest / 1e9,
                'buffer_length': duration,
            }
        # JSON strings and finite scalars are valid YAML, including arbitrary frame names.
        return json.dumps(fields, indent=2)

    def can_transform(
        self, target_frame, source_frame, time, timeout=0.0, return_debug_tuple=False
    ):
        return super().can_transform(target_frame, source_frame, time, timeout, return_debug_tuple)

    def can_transform_core(self, target_frame, source_frame, time):
        success, reason = self.can_transform(target_frame, source_frame, time, return_debug_tuple=True)
        return int(success), '' if success else reason

    def can_transform_full_core(self, target_frame, target_time, source_frame, source_time, fixed_frame):
        success, reason = self.can_transform_full(
            target_frame, target_time, source_frame, source_time, fixed_frame, return_debug_tuple=True
        )
        return int(success), '' if success else reason

    def get_latest_common_time(self, target_frame, source_frame):
        stamp = self.lookup_transform_core(target_frame, source_frame, 0).header.stamp
        return Time(nanoseconds=stamp.sec * 1_000_000_000 + stamp.nanosec)

    def _frameExists(self, name):
        return bool(self._native.get_frame_id(name))

    def _getFrameStrings(self):
        return [frame for frame, *_ in self._native.frame_history()]

    def _allFramesAsDot(self, time=None):
        edges = [f'  {json.dumps(parent)} -> {json.dumps(frame)};'
                 for frame, parent, *_ in self._native.frame_history() if parent]
        return '\n'.join(['digraph G {', *edges, '}'])

    def _chain(self, target_frame, target_time, source_frame, source_time, fixed_frame):
        status, frames = self._native.frame_chain(
            target_frame, _ns(target_time), source_frame, _ns(source_time), fixed_frame
        )
        if status != Status.OK:
            raise _EXCEPTIONS.get(status, LookupException)(_native.describe(status))
        return frames

    def lookupVelocityCore(self, tracking_frame, observation_frame, time, averaging_interval):
        return self.lookupVelocityFullCore(
            tracking_frame, observation_frame, observation_frame, (0.0, 0.0, 0.0),
            tracking_frame, time, averaging_interval
        )

    def lookupVelocityFullCore(
        self, tracking_frame, observation_frame, reference_frame, reference_point,
        reference_point_frame, time, averaging_interval
    ):
        status, linear, angular = self._native.lookup_velocity(
            tracking_frame, observation_frame, reference_frame, reference_point,
            reference_point_frame, _ns(time), _timeout_ns(averaging_interval)
        )
        if status != Status.OK:
            raise _EXCEPTIONS.get(status, LookupException)(_native.describe(status))
        return linear, angular

    def lookup_transform(self, target_frame, source_frame, time, timeout=0.0):
        return _message(lambda: self._lookup(target_frame, source_frame, time, timeout),
                        target_frame, source_frame)

    def lookup_transform_core(self, target_frame, source_frame, time):
        return self.lookup_transform(target_frame, source_frame, time)

    def lookup_transform_full(
        self, target_frame, target_time, source_frame, source_time, fixed_frame, timeout=0.0
    ):
        return _message(lambda: self._lookup_full(
            target_frame, target_time, source_frame, source_time, fixed_frame, timeout
        ), target_frame, source_frame)

    def lookup_transform_full_core(self, target_frame, target_time, source_frame, source_time, fixed_frame):
        return self.lookup_transform_full(target_frame, target_time, source_frame, source_time, fixed_frame)

    def _wait(self, initial, wait, target, source, timeout):
        try:
            loop = asyncio.get_running_loop()
        except RuntimeError:
            loop = None
        node = self._node
        executor = node.executor if node is not None else None
        future = loop.create_future() if loop is not None else _RosFuture(executor)

        def worker():
            try:
                value, error = None, None
                try:
                    value = _as_message(wait(timeout_ns, token), target, source)
                except Exception as failure:
                    error = failure
                finally:
                    with self._pending_lock:
                        self._pending.pop(future, None)
                if loop is None:
                    future.complete(value, error)
                else:
                    try:
                        loop.call_soon_threadsafe(_complete, future, value, error)
                    except RuntimeError:
                        # The event loop may already have shut down.
                        pass
            finally:
                with self._pending_lock:
                    self._workers.remove(threading.current_thread())

        try:
            result = initial()
            if result.status not in _RETRYABLE:
                future.set_result(_as_message(result, target, source))
                return future
            timeout_ns = _INFINITE_NS if timeout is None else _timeout_ns(timeout)
            if timeout_ns <= 0:
                raise TimeoutException('transform lookup timed out')
            token = _native.Cancellation()
            future.add_done_callback(lambda finished: token.cancel() if finished.cancelled() else None)
            thread = threading.Thread(target=worker, daemon=True)
            with self._pending_lock:
                if self._closed or len(self._pending) >= _MAX_PENDING:
                    raise LookupException('tf2_shm cannot accept another pending transform request')
                self._pending[future] = token
                self._workers.add(thread)
                try:
                    thread.start()
                except RuntimeError:
                    self._pending.pop(future)
                    self._workers.remove(thread)
                    raise
        except TransformError as error:
            future.set_exception(_EXCEPTIONS.get(error.status, LookupException)(str(error)))
        except Exception as error:
            future.set_exception(error)
        return future

    def wait_for_transform_async(self, target_frame, source_frame, time, timeout=None):
        """Return a ROS or asyncio future for the requested transform."""
        return self._wait(
            lambda: self._lookup(target_frame, source_frame, time, 0.0),
            lambda ns, token: self._native.lookup_cancellable(
                target_frame, source_frame, _ns(time), ns, token
            ), target_frame, source_frame, timeout
        )

    async def lookup_transform_async(self, target_frame, source_frame, time, timeout=None):
        return await self.wait_for_transform_async(target_frame, source_frame, time, timeout)

    def wait_for_transform_full_async(
        self, target_frame, target_time, source_frame, source_time, fixed_frame, timeout=None
    ):
        """Wait for both legs of a two-time lookup under one deadline."""
        return self._wait(
            lambda: self._lookup_full(target_frame, target_time, source_frame, source_time, fixed_frame, 0.0),
            lambda ns, token: self._native.lookup_full_cancellable(
                target_frame, _ns(target_time), source_frame, _ns(source_time), fixed_frame, ns, token
            ), target_frame, source_frame, timeout
        )

    async def lookup_transform_full_async(
        self, target_frame, target_time, source_frame, source_time, fixed_frame, timeout=None
    ):
        return await self.wait_for_transform_full_async(
            target_frame, target_time, source_frame, source_time, fixed_frame, timeout
        )
