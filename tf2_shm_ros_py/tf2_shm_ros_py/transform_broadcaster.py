# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Publish dynamic TF through shared memory, ROS, or both."""

from dataclasses import dataclass
from enum import Enum
from threading import Lock

from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster as RosTransformBroadcaster
from tf2_shm import InsertStatus, _native


class BroadcastMode(str, Enum):
    """Choose whether and when to publish the ROS TF message."""

    SHM_ONLY = 'shm_only'
    SHM_THEN_TF = 'shm_then_tf'
    TF_THEN_SHM = 'tf_then_shm'


@dataclass(frozen=True)
class BroadcastResult:
    """Direct-write status and optional error for one transform in a batch."""

    status: InsertStatus | None
    error: str = ''


class TransformBroadcaster(RosTransformBroadcaster):
    """Broadcast on fixed shared-memory edges using the TF2 publisher API."""

    def __init__(self, node, qos=None, *, mode=BroadcastMode.SHM_THEN_TF,
                 shm_namespace='default', shm_prefix='tf2_shm', domain_id=None):
        self._mode = BroadcastMode(mode)
        if domain_id is None:
            domain_id = node.context.get_domain_id()
        self._writers = _native._DirectWriterCache(domain_id, shm_namespace, shm_prefix)
        self._lock = Lock()
        self._logger = node.get_logger()
        self.pub_tf = None
        if self._mode != BroadcastMode.SHM_ONLY:
            super().__init__(node, qos)

    def sendTransform(self, transform):
        """Send a transform, list, or iterable of transforms in the configured order."""
        transforms = [transform] if isinstance(transform, TransformStamped) else list(transform)
        self._send(transforms, False)

    def sendTransformBatch(self, transforms):
        """Send one batch and return a direct-write result per input."""
        transforms = list(transforms)
        return self._send(transforms, True) if transforms else []

    def _send(self, transforms, collect_results):
        with self._lock:
            if self._mode == BroadcastMode.TF_THEN_SHM:
                try:
                    super().sendTransform(transforms)
                finally:
                    results = self._write_shm(transforms, collect_results)
            else:
                results = self._write_shm(transforms, collect_results)
                if self._mode == BroadcastMode.SHM_THEN_TF:
                    super().sendTransform(transforms)
            return results

    def _write_shm(self, transforms, collect_results):
        first_error = None
        results = [] if collect_results else None
        for transform in transforms:
            parent = transform.header.frame_id
            child = transform.child_frame_id
            stamp = transform.header.stamp
            pos = transform.transform.translation
            rot = transform.transform.rotation
            status = None
            try:
                status = self._writers.insert(parent, child, stamp.sec * 1_000_000_000 + stamp.nanosec,
                                              (pos.x, pos.y, pos.z), (rot.x, rot.y, rot.z, rot.w))
            except (RuntimeError, ValueError) as error:
                reason = str(error)
            else:
                if status in (InsertStatus.ACCEPTED, InsertStatus.DUPLICATE) or (
                    status is None and self._mode != BroadcastMode.SHM_ONLY
                ):
                    reason = ''
                else:
                    reason = 'no configured ring available' if status is None else status.name.lower()
            if results is not None:
                results.append(BroadcastResult(status, reason))
                continue
            if not reason:
                continue
            message = f'Could not write {parent} to {child} in shared memory ({reason})'
            if self._mode == BroadcastMode.SHM_ONLY:
                if first_error is None:
                    first_error = message
            else:
                self._logger.warning(message, throttle_duration_sec=1.0)
        if first_error is not None:
            raise RuntimeError(first_error)
        return results
