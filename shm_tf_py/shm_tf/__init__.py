# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Provide Python lookup methods over the native shared memory reader.

"""Native shared memory TF readers and writers without ROS initialization."""

from dataclasses import dataclass

from . import _native

BatchInsertion = _native.BatchInsertion
FrameHandle = _native.FrameHandle
DirectRingWriter = _native.DirectRingWriter
TransformWriter = _native.TransformWriter
TransformWriterOptions = _native.TransformWriterOptions
EnqueueStatus = _native.EnqueueStatus
QueueStats = _native.QueueStats
GraphWriter = _native.GraphWriter
Insertion = _native.Insertion
InsertStatus = _native.InsertStatus
Cancellation = _native.Cancellation
Status = _native.Status
TransformUpdate = _native.TransformUpdate
futex_waitv_supported = _native.futex_waitv_supported
ring_size_bytes = _native.ring_size_bytes
__all__ = ['BatchInsertion', 'Buffer', 'BufferInfo', 'Cancellation', 'DirectRingWriter', 'FrameHandle', 'FrameInfo',
           'TransformWriter', 'TransformWriterOptions', 'EnqueueStatus', 'QueueStats',
           'GraphVersion', 'GraphWriter', 'Insertion', 'InsertStatus', 'LookupInspection',
           'RegistryAbiMismatch', 'Status', 'TransformError', 'TransformUpdate', 'futex_waitv_supported',
           'ring_size_bytes']


@dataclass(frozen=True)
class BufferInfo:
    """Registry counts and shared-memory sizes for the current listener instance."""

    instance_id: int
    revision: int
    max_frames: int
    known_frames: int
    static_frames: int
    dynamic_frames: int
    registry_bytes: int
    published_ring_bytes: int
    reserved_shm_bytes: int


@dataclass(frozen=True)
class GraphVersion:
    """Listener instance and registry revision within one shared-memory namespace."""

    instance_id: int
    revision: int


@dataclass(frozen=True)
class FrameInfo:
    """Registry metadata and history bounds for one frame."""

    parent: str | None
    capacity: int
    is_static: bool | None
    retained_samples: int
    oldest_ns: int | None
    newest_ns: int | None


@dataclass(frozen=True)
class LookupInspection:
    """Lookup outcome and optional context for a missing frame or history sample."""

    status: Status
    timestamp_ns: int
    unknown_target: bool
    unknown_source: bool
    child: str
    current_parent: str
    requested_ns: int
    oldest_ns: int | None
    newest_ns: int | None


class TransformError(RuntimeError):
    """Native lookup failed. The status identifies the underlying cause."""

    def __init__(self, status, context=''):
        self.status = status
        super().__init__(f'{_native.describe(status)}{context}')


class RegistryAbiMismatch(TransformError):
    """The active listener publishes an incompatible version of the registry."""

    def __init__(self, listener_abi, expected_abi):
        self.listener_abi = listener_abi
        self.expected_abi = expected_abi
        super().__init__(Status.MAPPING_ERROR,
                         f': registry ABI mismatch (listener uses ABI {listener_abi}, '
                         f'client expects ABI {expected_abi})')


def _ns(value):
    return getattr(value, 'nanoseconds', value)


def _timeout_ns(value):
    if hasattr(value, 'nanoseconds'):
        return value.nanoseconds
    return round(value * 1_000_000_000)


def _check(status, context=''):
    if status != Status.OK:
        raise TransformError(status, context)


def _validate_names(*frames):
    for frame in frames:
        if isinstance(frame, str) and (not frame or frame.startswith('/')):
            raise TransformError(Status.INVALID_ARGUMENT, f': {frame!r}')


class Buffer:
    """Read-only shared memory TF client. Timeouts are in seconds.

    Set use_shared_backend=False to give this buffer its own local cache.
    """

    def __init__(
        self, *, domain_id=None, shm_namespace='default', shm_prefix='shm_tf',
        eager_mapping=False, prefault=False, max_retries=8, max_depth=1024, recent_samples=4,
        use_shared_backend=True,
    ):
        self._native = _native.Buffer(
            domain_id, shm_namespace, shm_prefix, eager_mapping, prefault,
            max_retries, max_depth, recent_samples,
            use_shared_backend=use_shared_backend,
        )

    def close(self):
        """Close the client and wake pending lookups."""
        self._native.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def get_frame_id(self, frame_name):
        """Resolve a string to a listener-instance-bound handle."""
        _validate_names(frame_name)
        handle = self._native.get_frame_id(frame_name)
        if not handle:
            raise TransformError(Status.UNKNOWN_FRAME, f': {frame_name!r}')
        return handle

    def buffer_info(self):
        """Inspect the listener summary without opening rings when using lazy mapping."""
        status, mismatch, *fields = self._native.buffer_info()
        if mismatch is not None:
            raise RegistryAbiMismatch(*mismatch)
        _check(status)
        return BufferInfo(*fields)

    @property
    def discovery_name(self):
        """Return the POSIX shared memory name this buffer uses for discovery."""
        return self._native.discovery_name

    def inspect_lookup(self, target_frame, source_frame, timestamp_ns=0):
        """Check a lookup without waiting and return its status and diagnostic details."""
        _validate_names(target_frame, source_frame)
        return LookupInspection(
            *self._native.inspect_lookup(target_frame, source_frame, _ns(timestamp_ns)),
        )

    def frame_topology(self, *, include_types=False):
        """Return each frame's current parent or None for roots.

        With include_types=True, each value is (parent, is_static).
        is_static is None for frames without a ring. No history is mapped.
        """
        status, parents = self._native.frame_topology(include_types)
        _check(status)
        return parents

    def wait_for_graph_change(self, since=None, timeout=0.0, *, cancellation=None):
        """Return a newer GraphVersion, or None if the timeout expires.

        Omit since for the first available graph. Timeout is in seconds.
        Listener shutdown, buffer closure, and cancellation raise TransformError.
        """
        instance, revision = (since.instance_id, since.revision) if since is not None else (0, 0)
        status, instance, revision = self._native.wait_for_graph_change(
            instance, revision, _timeout_ns(timeout), cancellation,
        )
        if status == Status.TIMEOUT:
            return None
        _check(status)
        return GraphVersion(instance, revision)

    def watch_pose(self, target_frame, source_frame):
        """Yield (timestamp_ns, position, quaternion_xyzw) when the latest pose or time changes."""
        _validate_names(target_frame, source_frame)
        previous = None
        while True:
            previous = self._native.wait_for_transform_change(target_frame, source_frame, previous)
            _check(previous.status)
            position, rotation = previous.pose()
            yield previous.timestamp, position, rotation

    def frame_info(self, frame_name):
        """Inspect one frame. Map only its ring when using lazy mapping."""
        _validate_names(frame_name)
        status, parent, capacity, has_buffer, is_static, samples, oldest, newest = (
            self._native.frame_info(frame_name)
        )
        _check(status, f': {frame_name!r}')
        return FrameInfo(parent or None, capacity, is_static if has_buffer else None,
                         samples, oldest if samples else None, newest if samples else None)

    def frame_chain(self, target_frame, source_frame, timestamp_ns=0):
        """Return the lookup path from source to target at the requested time."""
        _validate_names(target_frame, source_frame)
        timestamp_ns = _ns(timestamp_ns)
        # A fixed frame equal to the target leaves the second lookup leg as identity.
        status, frames = self._native.frame_chain(
            target_frame, timestamp_ns, source_frame, timestamp_ns, target_frame,
        )
        _check(status, f' ({source_frame} -> {target_frame})')
        return frames

    def _handle(self, frame):
        return self.get_frame_id(frame) if isinstance(frame, str) else frame

    def preload(self, frame):
        """Map one frame's ring ahead of its first lookup."""
        _check(self._native.preload(self._handle(frame)))

    def prepare(self, target_frame, source_frame):
        """Map and cache the current path between two frames."""
        _check(self._native.prepare(self._handle(target_frame), self._handle(source_frame)))

    def _lookup(self, target, source, time, timeout, check_only=False):
        _validate_names(target, source)
        if not (isinstance(target, str) and isinstance(source, str)):
            target, source = self._handle(target), self._handle(source)
        lookup = self._native.transform_status if check_only else self._native.lookup
        return lookup(target, source, _ns(time), _timeout_ns(timeout))

    def _lookup_full(self, target, target_time, source, source_time, fixed, timeout,
                     check_only=False):
        _validate_names(target, source, fixed)
        if not all(isinstance(frame, str) for frame in (target, source, fixed)):
            target, source, fixed = map(self._handle, (target, source, fixed))
        lookup = self._native.transform_status_full if check_only else self._native.lookup_full
        return lookup(
            target, _ns(target_time), source, _ns(source_time), fixed, _timeout_ns(timeout)
        )

    @staticmethod
    def _can_lookup(operation, debug):
        try:
            status = operation()
        except TransformError as error:
            return (False, str(error)) if debug else False
        return (status == Status.OK, _native.describe(status)) if debug else status == Status.OK

    def can_transform(
        self, target_frame, source_frame, timestamp_ns, timeout=0.0, return_debug_tuple=False
    ):
        return self._can_lookup(
            lambda: self._lookup(target_frame, source_frame, timestamp_ns, timeout, check_only=True),
            return_debug_tuple,
        )

    def can_transform_full(
        self, target_frame, target_time, source_frame, source_time, fixed_frame,
        timeout=0.0, return_debug_tuple=False,
    ):
        return self._can_lookup(lambda: self._lookup_full(
            target_frame, target_time, source_frame, source_time, fixed_frame, timeout, check_only=True
        ), return_debug_tuple)

    def lookup_matrix(self, target_frame, source_frame, timestamp_ns, timeout=0.0):
        """Return a 4×4 matrix mapping the source frame into the target frame."""
        result = self._lookup(target_frame, source_frame, timestamp_ns, timeout)
        _check(result.status)
        return result.matrix()

    def lookup_pose(
        self, target_frame, source_frame, timestamp_ns, timeout=0.0, *, return_timestamp=False,
    ):
        """Return translation and an XYZW quaternion, optionally prefixed by time in ns."""
        result = self._lookup(target_frame, source_frame, timestamp_ns, timeout)
        _check(result.status)
        return (result.timestamp, *result.pose()) if return_timestamp else result.pose()

    def lookup_matrix_full(
        self, target_frame, target_time, source_frame, source_time, fixed_frame,
        timeout=0.0,
    ):
        result = self._lookup_full(
            target_frame, target_time, source_frame, source_time, fixed_frame, timeout
        )
        _check(result.status)
        return result.matrix()

    def lookup_pose_full(
        self, target_frame, target_time, source_frame, source_time, fixed_frame,
        timeout=0.0, *, return_timestamp=False,
    ):
        """Return the two-time pose, optionally prefixed by the resolved target time in ns."""
        result = self._lookup_full(
            target_frame, target_time, source_frame, source_time, fixed_frame, timeout
        )
        _check(result.status)
        return (result.timestamp, *result.pose()) if return_timestamp else result.pose()

    lookup_transform = lookup_pose
    lookup_transform_full = lookup_pose_full

    def _batch(self, target, source, times, points=None, fixed=None, target_time=0):
        target, source = self._handle(target), self._handle(source)
        status, completed, values = self._native.batch(
            target, source, times, points,
            self._handle(fixed) if fixed is not None else source,
            _ns(target_time), fixed is not None,
        )
        _check(status, f' at batch index {completed}')
        return values

    def lookup_matrices(self, target_frame, source_frame, timestamps_ns):
        """Return one 4×4 matrix per timestamp in the input order."""
        return self._batch(target_frame, source_frame, timestamps_ns)

    def transform_points(self, target_frame, source_frame, points, timestamps_ns):
        """Map each XYZ point at its corresponding timestamp."""
        return self._batch(target_frame, source_frame, timestamps_ns, points)

    def lookup_matrices_full(
        self, target_frame, target_time, source_frame, timestamps_ns, fixed_frame
    ):
        return self._batch(
            target_frame, source_frame, timestamps_ns, fixed=fixed_frame, target_time=target_time
        )

    def transform_points_full(
        self, target_frame, target_time, source_frame, points, timestamps_ns, fixed_frame
    ):
        """Deskew XYZ points into one target time through a fixed reference frame."""
        return self._batch(
            target_frame, source_frame, timestamps_ns, points, fixed_frame, target_time
        )
