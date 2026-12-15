# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Generate stationary odometry, rotating mast and global pose measurements."""

import math
import sys

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState
from tf2_shm_ros_py import BroadcastMode, TransformBroadcaster


def control(node):
    joints = node.create_publisher(JointState, 'joint_states', 10)
    broadcaster = TransformBroadcaster(node, shm_namespace='rover', mode=BroadcastMode.SHM_ONLY)
    odom = TransformStamped(child_frame_id='base_link')
    odom.header.frame_id = 'odom'
    odom.transform.translation.x = 1.0
    odom.transform.rotation.w = 1.0

    def update():
        now = node.get_clock().now()
        odom.header.stamp = now.to_msg()
        broadcaster.sendTransform(odom)
        joint = JointState(name=['mast_pan'], position=[math.sin(now.nanoseconds * 1e-9)])
        joint.header.stamp = odom.header.stamp
        joints.publish(joint)

    node.create_timer(0.02, update)


def navigation(node):
    poses = node.create_publisher(PoseWithCovarianceStamped, 'global_pose', 10)
    measurement = PoseWithCovarianceStamped()
    measurement.header.frame_id = 'map'
    measurement.pose.pose.position.x = 3.0
    measurement.pose.pose.orientation.w = 1.0
    for i in (0, 7, 35):
        measurement.pose.covariance[i] = 0.01

    def update():
        measurement.header.stamp = node.get_clock().now().to_msg()
        poses.publish(measurement)

    node.create_timer(0.05, update)


if __name__ == '__main__':
    host = sys.argv[1]
    rclpy.init()
    node = rclpy.create_node('rover_demo_' + host)
    try:
        if host == 'control':
            # Wait for the listener to reserve our ring before the first direct write.
            from tf2_shm import Buffer
            with Buffer(shm_namespace='rover') as buffer:
                if not buffer.wait_for_graph_change(timeout=10):
                    raise RuntimeError('No control listener')
            control(node)
        else:
            navigation(node)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
