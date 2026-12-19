# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Provide the ROS Python buffer API over read-only native lookups.

"""ROS message, future, and TF2 compatibility for the shared-memory reader."""

import asyncio
from dataclasses import dataclass
import json
import threading
from time import monotonic_ns
import weakref

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped
from rclpy.clock import Clock
from rclpy.task import Future
from rclpy.time import Time
from tf2_msgs.srv import FrameGraph
from tf2_ros import (
    BufferInterface, ConnectivityException, ExtrapolationException, InvalidArgumentException,
    LookupException, TimeoutException,
)

from shm_tf import Buffer as NativeBuffer
from shm_tf import Status, TransformError, _native, _ns, _timeout_ns

from .transform_broadcaster import BroadcastMode, BroadcastResult, TransformBroadcaster

__all__ = ['BroadcastMode', 'BroadcastResult', 'Buffer', 'TransformBroadcaster']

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


def _header_time_ns(stamp):
    # TF2's transform helpers pass the stamped message's header time directly.
    if isinstance(stamp, TimeMsg):
        return stamp.sec * 1_000_000_000 + stamp.nanosec
    return stamp


class _RosFuture(Future):
    """Serialize external cancellation and native completion."""

    def __init__(self, executor, reader):
        super().__init__(executor=executor)
        self._reader = reader
        self._completion_lock = threading.RLock()

    def cancel(self):
        with self._completion_lock:
            # Without an executor, cancel() invokes application callbacks inline.
            # A callback may immediately reuse this request's slot.
            if not self.done() and not self.cancelled():
                reader = self._reader()
                if reader is not None:
                    reader._cancel_wait(self)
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


@dataclass
class _Wait:
    future: object
    loop: object
    executor: object
    target: str
    source: str
    deadline: int
    blocking_lookup: object
    identifier: int = 0
    token: object = None

    def remaining(self):
        return max(0, self.deadline - monotonic_ns())


def _drain_async(reader, results):
    # Keep only a weak reference while idle so a discarded ROS buffer can close.
    while completed := results.wait():
        buffer = reader()
        if buffer is None:
            return
        for identifier, result in completed:
            buffer._shared_completion(identifier, result)
        del buffer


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
        self._async_results = None
        self._async_requests = {}
        self._dispatcher = None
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
            results = self._async_results
        super().close()
        if results is not None:
            results.close()

    def close(self):
        self._stop_waits()
        with self._pending_lock:
            node, self._node = self._node, None
            # A callback delivered on a worker may close its own buffer.
            workers = self._workers | ({self._dispatcher} if self._dispatcher else set())
            if threading.current_thread() in workers:
                workers = ()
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
        raise InvalidArgumentException('shm_tf histories can only be updated by the listener')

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
                'parent': parent, 'broadcaster': 'shm_tf',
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
        return _message(
            lambda: self._lookup(target_frame, source_frame, _header_time_ns(time), timeout),
            target_frame, source_frame,
        )

    def lookup_transform_core(self, target_frame, source_frame, time):
        return self.lookup_transform(target_frame, source_frame, time)

    def lookup_transform_full(
        self, target_frame, target_time, source_frame, source_time, fixed_frame, timeout=0.0
    ):
        return _message(
            lambda: self._lookup_full(
                target_frame, _header_time_ns(target_time), source_frame,
                _header_time_ns(source_time), fixed_frame, timeout,
            ),
            target_frame, source_frame,
        )

    def lookup_transform_full_core(self, target_frame, target_time, source_frame, source_time, fixed_frame):
        return self.lookup_transform_full(target_frame, target_time, source_frame, source_time, fixed_frame)

    def _finish_wait(self, request, result=None, failure=None):
        if failure is None:
            try:
                result = _as_message(result, request.target, request.source)
            except Exception as error:
                failure = error
        if request.loop is None:
            request.future.complete(result, failure)
        else:
            try:
                request.loop.call_soon_threadsafe(_complete, request.future, result, failure)
            except RuntimeError:
                # The event loop may already have shut down.
                pass

    def _start_dedicated(self, request):
        # Called with the pending lock held. The fallback keeps its own cancellation token.
        def worker():
            try:
                value, error = None, None
                try:
                    value = request.blocking_lookup(request.remaining(), request.token)
                    if value.status in _RETRYABLE:
                        error = TimeoutException('transform lookup timed out')
                except Exception as failure:
                    error = failure
                with self._pending_lock:
                    active = self._pending.pop(request.future, None)
                if active is not None:
                    self._finish_wait(request, value, error)
            finally:
                with self._pending_lock:
                    self._workers.remove(threading.current_thread())

        request.token = _native.Cancellation()
        thread = threading.Thread(target=worker, daemon=True)
        self._workers.add(thread)
        try:
            thread.start()
        except RuntimeError:
            self._workers.remove(thread)
            raise

    def _shared_completion(self, identifier, result):
        error = None
        with self._pending_lock:
            request = self._async_requests.pop(identifier, None)
            if request is None:
                return
            if result is None:
                try:
                    if self._closed:
                        raise LookupException('transform listener or client stopped')
                    self._start_dedicated(request)
                    return
                except Exception as failure:
                    error = failure
            self._pending.pop(request.future, None)
        self._finish_wait(request, result, error)

    def _cancel_wait(self, future):
        with self._pending_lock:
            request = self._pending.pop(future, None)
            if request is None:
                return
            if request.token is not None:
                request.token.cancel()
            else:
                self._async_requests.pop(request.identifier, None)
                self._async_results.erase(request.identifier)

    def _wait(self, initial, wait, target, source, source_time, timeout, fixed='', target_time=0):
        started = monotonic_ns()
        try:
            loop = asyncio.get_running_loop()
        except RuntimeError:
            loop = None
        node = self._node
        executor = node.executor if node is not None else None
        reader = weakref.ref(self)
        future = loop.create_future() if loop is not None else _RosFuture(executor, reader)

        try:
            result = initial()
            if result.status not in _RETRYABLE:
                future.set_result(_as_message(result, target, source))
                return future
            timeout_ns = _INFINITE_NS if timeout is None else _timeout_ns(timeout)
            if timeout_ns <= 0:
                raise TimeoutException('transform lookup timed out')
            request = _Wait(future, loop, executor, target, source, started + timeout_ns, wait)
            # ROS futures handle cancellation directly, avoiding an extra executor
            # task for every successful lookup. asyncio owns its future type.
            if loop is not None:
                def cancel_if_needed(finished):
                    owner = reader()
                    if owner is not None and finished.cancelled():
                        owner._cancel_wait(finished)

                future.add_done_callback(cancel_if_needed)
            with self._pending_lock:
                if self._closed or len(self._pending) >= _MAX_PENDING:
                    raise LookupException('shm_tf cannot accept another pending transform request')
                self._pending[future] = request
                try:
                    # ROS futures without an executor invoke arbitrary user callbacks inline.
                    # Use a dedicated wait for those so a callback cannot block this dispatcher.
                    share = loop is not None or executor is not None
                    if share and self._async_results is None:
                        results = _native.AsyncResults.start(self._native)
                        if results is not None:
                            dispatcher = threading.Thread(target=_drain_async, args=(reader, results),
                                                          daemon=True)
                            weakref.finalize(self, results.close)
                            dispatcher.start()
                            self._async_results, self._dispatcher = results, dispatcher
                    if share and self._async_results is not None:
                        identifier = self._async_results.add(
                            self._native, target, source, _ns(source_time), fixed,
                            _ns(target_time), request.remaining(),
                        )
                        if identifier:
                            request.identifier = identifier
                            self._async_requests[identifier] = request
                            return future
                    self._start_dedicated(request)
                except Exception:
                    self._pending.pop(future)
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
            ), target_frame, source_frame, time, timeout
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
            ), target_frame, source_frame, source_time, timeout, fixed_frame, target_time
        )

    async def lookup_transform_full_async(
        self, target_frame, target_time, source_frame, source_time, fixed_frame, timeout=None
    ):
        return await self.wait_for_transform_full_async(
            target_frame, target_time, source_frame, source_time, fixed_frame, timeout
        )
