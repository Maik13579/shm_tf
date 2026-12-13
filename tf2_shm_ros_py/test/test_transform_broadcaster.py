# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Check publication order and direct writer lifetime through the ROS API."""

import time

from geometry_msgs.msg import TransformStamped
import pytest
import rclpy
from rclpy.context import Context

from tf2_shm import Buffer, GraphWriter, InsertStatus
from tf2_shm.ros import BroadcastMode, TransformBroadcaster


@pytest.fixture
def node():
    context = Context()
    context.init(domain_id=89)
    instance = rclpy.create_node('shm_broadcaster_test', context=context)
    try:
        yield instance
    finally:
        instance.destroy_node()
        context.shutdown()


def sample(stamp=10, parent='map', child='odom'):
    tf = TransformStamped()
    tf.header.frame_id = parent
    tf.child_frame_id = child
    tf.header.stamp.nanosec = stamp
    tf.transform.translation.x = 2.0
    tf.transform.rotation.w = 1.0
    return tf


def space(node):
    return {'shm_namespace': f'broadcaster_{time.monotonic_ns()}',
            'domain_id': node.context.get_domain_id()}


@pytest.mark.parametrize(('mode', 'visible_at_publish'), [
    (None, True), (BroadcastMode.SHM_THEN_TF, True), ('tf_then_shm', False),
])
def test_mixed_batch_preserves_ros_message_and_requested_order(node, mode, visible_at_publish):
    options = space(node)
    with GraphWriter(**options, direct_writers={'odom': 'map'}) as owner, Buffer(**options) as buffer:
        args = {} if mode is None else {'mode': mode}
        broadcaster = TransformBroadcaster(node, 20, shm_namespace=options['shm_namespace'], **args)
        assert broadcaster.pub_tf.topic_name == '/tf'
        delegated = sample()
        ordinary = sample(parent='odom', child='base')
        seen = []

        class Publisher:
            def publish(self, message):
                seen.append(message)
                assert buffer.can_transform('map', 'odom', 10) == visible_at_publish

        broadcaster.pub_tf = Publisher()
        results = broadcaster.sendTransformBatch(iter((delegated, ordinary)))
        assert [result.status for result in results] == [InsertStatus.ACCEPTED, None]
        assert all(not result.error for result in results)
        assert len(seen) == 1
        assert seen[0].transforms == [delegated, ordinary]
        assert buffer.can_transform('map', 'odom', 10)
        assert not buffer.can_transform('odom', 'base', 10)
        owner.heartbeat()


def test_shm_only_creates_no_ros_publisher_and_reopens_a_changed_edge(node):
    options = space(node)
    namespace = options['shm_namespace']
    broadcaster = TransformBroadcaster(node, **options, mode=BroadcastMode.SHM_ONLY)
    assert broadcaster.pub_tf is None
    with GraphWriter(**options, direct_writers={'odom': 'map'}), Buffer(**options) as buffer:
        broadcaster.sendTransform(sample())
        assert buffer.can_transform('map', 'odom', 10)
        with pytest.raises(RuntimeError, match='conflict'):
            broadcaster.sendTransform(sample(11, parent='world'))
        with pytest.raises(RuntimeError, match='configured ring'):
            broadcaster.sendTransform(sample(child='ordinary'))
        results = broadcaster.sendTransformBatch([sample(child='ordinary'), sample(11)])
        assert results[0].status is None
        assert 'configured ring' in results[0].error
        assert results[1].status == InsertStatus.ACCEPTED
        assert buffer.can_transform('map', 'odom', 11)
    with GraphWriter(**options, direct_writers={'odom': 'world'}):
        broadcaster.sendTransform(sample(12, parent='world'))
        with Buffer(shm_namespace=namespace, domain_id=options['domain_id']) as buffer:
            assert buffer.can_transform('world', 'odom', 12)


def test_ros_publish_failure_can_still_write_the_ring(node):
    options = space(node)
    with GraphWriter(**options, direct_writers={'odom': 'map'}), Buffer(**options) as buffer:
        broadcaster = TransformBroadcaster(node, mode='tf_then_shm', **options)

        class Publisher:
            def publish(self, message):
                raise RuntimeError('publish failed')

        broadcaster.pub_tf = Publisher()
        with pytest.raises(RuntimeError, match='publish failed'):
            broadcaster.sendTransform(sample())
        assert buffer.can_transform('map', 'odom', 10)
