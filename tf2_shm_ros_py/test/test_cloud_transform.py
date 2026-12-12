# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Exercise the inherited TF2 PointCloud2 API with controlled transform arrivals."""

from array import array
from concurrent.futures import ThreadPoolExecutor, TimeoutError as FutureTimeoutError
import os
from select import select
import struct
import subprocess
import sys
from threading import Event
import time

import pytest


def sample(parent, child, stamp, x):
    from geometry_msgs.msg import TransformStamped
    from rclpy.time import Time

    message = TransformStamped()
    message.header.frame_id = parent
    message.header.stamp = Time(nanoseconds=stamp).to_msg()
    message.child_frame_id = child
    message.transform.translation.x = float(x)
    message.transform.rotation.w = 1.0
    return message


@pytest.fixture(params=('stock', 'shared'))
def reader(request):
    from tf2_ros import Buffer as StockBuffer, ExtrapolationException, TimeoutException
    import tf2_sensor_msgs  # noqa: F401  Registers the PointCloud2 conversion.

    from tf2_shm.ros import Buffer as SharedBuffer

    # Match the frame history in the independent native writer fixture.
    if request.param == 'stock':
        buffer = StockBuffer()
        buffer.set_transform_static(sample('fixed', 'mount', 1, 4), 'test')
        for stamp in (10, 30):
            buffer.set_transform(sample('mount', 'robot/source', stamp, stamp), 'test')

        def publish_late_sample():
            buffer.set_transform(sample('mount', 'robot/source', 40, 40), 'test')

        yield buffer, publish_late_sample, ExtrapolationException
        return

    namespace = f'cloud_wait_{os.getpid()}_{time.monotonic_ns()}'
    with subprocess.Popen(
        [sys.executable, os.environ['TF2_SHM_TEST_WRITER'], namespace],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
    ) as writer, SharedBuffer(shm_namespace=namespace) as buffer:
        def publish_late_sample():
            writer.stdin.write('advance\n')
            writer.stdin.flush()

        try:
            assert select([writer.stdout], [], [], 5)[0]
            assert writer.stdout.readline().strip() == 'ready'
            yield buffer, publish_late_sample, TimeoutException
        finally:
            try:
                writer.communicate('stop\n', timeout=3)
            except subprocess.TimeoutExpired:
                writer.kill()
                raise
            assert writer.returncode == 0


@pytest.fixture
def cloud():
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2, PointField

    message = PointCloud2(height=1, width=1, is_dense=True, point_step=16, row_step=16)
    message.header.frame_id = 'robot/source'
    message.header.stamp = Time(nanoseconds=35).to_msg()
    message.fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
    message.data = array('B', struct.pack('<4f', 1.0, 2.0, 3.0, 25.0))
    return message


def check_cloud(input_cloud, result):
    assert result.header.frame_id == 'fixed'
    assert result.header.stamp == input_cloud.header.stamp
    assert result.fields == input_cloud.fields
    # At t=35, the moving edge is at x=35 and its static parent adds 4.
    assert struct.unpack('<4f', result.data) == pytest.approx((40.0, 2.0, 3.0, 25.0))


def test_stamped_cloud_waits_for_interpolation(reader, cloud):
    from rclpy.duration import Duration
    from tf2_ros import ExtrapolationException

    buffer, publish, _ = reader
    with pytest.raises(ExtrapolationException):
        buffer.transform(cloud, 'fixed')

    started = Event()

    def transform():
        started.set()
        return buffer.transform(cloud, 'fixed', timeout=Duration(seconds=2.0))

    with ThreadPoolExecutor(max_workers=1) as pool:
        pending = pool.submit(transform)
        assert started.wait(2.0)
        with pytest.raises(FutureTimeoutError):
            pending.result(timeout=0.03)
        publish()
        check_cloud(cloud, pending.result(timeout=2.0))


def test_stamped_cloud_lookup_expires_before_late_sample(reader, cloud):
    from rclpy.duration import Duration

    buffer, publish, deadline_error = reader
    started = time.monotonic()
    with pytest.raises(deadline_error):
        buffer.transform(cloud, 'fixed', timeout=Duration(seconds=0.1))
    assert time.monotonic() - started >= 0.09

    publish()
    check_cloud(cloud, buffer.transform(cloud, 'fixed', timeout=Duration(seconds=2.0)))
