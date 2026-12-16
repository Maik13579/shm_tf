# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Compatibility import for the optional ROS Python package."""

try:
    from shm_tf_ros_py import BroadcastMode, BroadcastResult, Buffer, TransformBroadcaster
except ModuleNotFoundError as error:
    if error.name != 'shm_tf_ros_py':
        raise
    raise ImportError('Install the shm_tf_ros_py ROS package to use shm_tf.ros') from error

__all__ = ['BroadcastMode', 'BroadcastResult', 'Buffer', 'TransformBroadcaster']
