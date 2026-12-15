# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Adapted for the TF2 buffer interface.
"""Portable TF2 lookup client using an existing ROS node and its executor."""

import math
from threading import RLock
from time import monotonic

from builtin_interfaces.msg import Duration, Time
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from tf2_ros import (
    BufferInterface, ConnectivityException, ExtrapolationException, InvalidArgumentException,
    LookupException, TimeoutException, TransformException,
)
from tf2_shm_interfaces.msg import BufferStatus as Status
from tf2_shm_interfaces.srv import (
    CanTransform, CanTransformFull, LookupTransform, LookupTransformFull,
)

from ._request import Pending

_SERVICES = {
    LookupTransform: 'lookup_transform', LookupTransformFull: 'lookup_transform_full',
    CanTransform: 'can_transform', CanTransformFull: 'can_transform_full',
}
_ERRORS = {
    Status.LOOKUP_ERROR: LookupException,
    Status.LISTENER_UNAVAILABLE: LookupException,
    Status.CONNECTIVITY_ERROR: ConnectivityException,
    Status.EXTRAPOLATION_ERROR: ExtrapolationException,
    Status.INVALID_ARGUMENT: InvalidArgumentException,
    Status.TIMEOUT: TimeoutException,
}


def _stamp(value):
    if value is None:
        return Time()
    result = value.to_msg() if hasattr(value, 'to_msg') else value
    if not isinstance(result, Time) or result.sec < 0 or result.nanosec >= 10**9:
        raise InvalidArgumentException('Expected a nonnegative ROS time')
    return result


def _duration(value):
    if hasattr(value, 'nanoseconds'):
        ns = value.nanoseconds
    elif isinstance(value, Duration):
        ns = value.sec * 10**9 + value.nanosec
        if value.nanosec >= 10**9:
            raise InvalidArgumentException('Unnormalized duration')
    else:
        if not math.isfinite(value) or not 0 <= value < 2**31:
            raise InvalidArgumentException('Expected a finite nonnegative ROS duration')
        ns = round(value * 10**9)
    sec, nsec = divmod(ns, 10**9)
    if not 0 <= sec < 2**31:
        raise InvalidArgumentException('Timeout outside ROS duration range')
    return Duration(sec=sec, nanosec=nsec)


def _decode(response):
    status = response.status
    if status.code != Status.OK:
        raise _ERRORS.get(status.code, TransformException)(status.message)
    if hasattr(response, 'can_transform'):
        return response.can_transform
    return response.transform


class BufferClient(BufferInterface):
    """Use a spinning ROS node. Prefer asynchronous calls from executor callbacks."""

    def __init__(self, node, provider='tf2_shm_lookup_provider', *, response_margin=2.0,
                 callback_group=None):
        super().__init__()
        prefix = provider.rstrip('/')
        if not prefix or not math.isfinite(response_margin) or not 0 < response_margin < 2**31:
            raise ValueError('Provide a nonempty provider and a positive response margin')
        self._node = node
        self._margin = response_margin
        self._group = callback_group or MutuallyExclusiveCallbackGroup()
        self._lock = RLock()
        self._pending = set()
        self._clients = {}
        self._closed = False
        try:
            for service, name in _SERVICES.items():
                self._clients[service] = node.create_client(
                    service, f'{prefix}/{name}', callback_group=self._group)
        except Exception:
            self.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def wait_for_server(self, timeout=2.0):
        """Check discovery of all four endpoints within one steady-time budget."""
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError('Invalid discovery timeout')
        end = monotonic() + timeout
        return not self._closed and all(
            client.wait_for_service(timeout_sec=max(0.0, end - monotonic()))
            for client in self._clients.values())

    def close(self):
        """Release service clients and cancel outstanding local futures."""
        with self._lock:
            if self._closed:
                return
            self._closed = True
            pending = list(self._pending)
        for request in pending:
            request.future.cancel()
        for client in self._clients.values():
            self._node.destroy_client(client)

    def _forget(self, pending):
        with self._lock:
            self._pending.discard(pending)

    def _send(self, service, target, source, timeout, *, blocking=False, **fields):
        duration = _duration(timeout)
        request = service.Request(target_frame=target, source_frame=source,
                                  timeout=duration, **fields)
        budget = duration.sec + duration.nanosec / 1e9 + self._margin
        with self._lock:
            if self._closed:
                raise LookupException('Buffer client closed')
            pending = Pending(self, self._clients[service], budget, _decode)
            self._pending.add(pending)
        pending.start(request, blocking)
        return pending.future.wait() if blocking else pending.future

    def lookup_transform(self, target_frame, source_frame, time=None, timeout=0.0):
        return self._send(LookupTransform, target_frame, source_frame, timeout,
                          time=_stamp(time), blocking=True)

    def lookup_transform_full(self, target_frame, target_time, source_frame, source_time,
                              fixed_frame, timeout=0.0):
        return self._send(LookupTransformFull, target_frame, source_frame, timeout,
                          target_time=_stamp(target_time), source_time=_stamp(source_time),
                          fixed_frame=fixed_frame, blocking=True)

    def wait_for_transform_async(self, target_frame, source_frame, time=None, timeout=5.0):
        """Return a cancellable rclpy future resolving to a TransformStamped."""
        return self._send(LookupTransform, target_frame, source_frame, timeout, time=_stamp(time))

    def wait_for_transform_full_async(self, target_frame, target_time, source_frame, source_time,
                                      fixed_frame, timeout=5.0):
        return self._send(LookupTransformFull, target_frame, source_frame, timeout,
                          target_time=_stamp(target_time), source_time=_stamp(source_time),
                          fixed_frame=fixed_frame)

    # rclpy futures also support await in ROS coroutines.
    lookup_transform_async = wait_for_transform_async
    lookup_transform_full_async = wait_for_transform_full_async

    def _can(self, service, target, source, timeout, debug, **fields):
        try:
            value = self._send(service, target, source, timeout, blocking=True, **fields)
            return (value, '') if debug else value
        except TransformException as error:
            return (False, str(error)) if debug else False

    def can_transform(self, target_frame, source_frame, time=None, timeout=0.0,
                      return_debug_tuple=False):
        return self._can(CanTransform, target_frame, source_frame, timeout,
                         return_debug_tuple, time=_stamp(time))

    def can_transform_full(self, target_frame, target_time, source_frame, source_time,
                           fixed_frame, timeout=0.0, return_debug_tuple=False):
        return self._can(CanTransformFull, target_frame, source_frame, timeout,
                         return_debug_tuple, target_time=_stamp(target_time),
                         source_time=_stamp(source_time), fixed_frame=fixed_frame)
