# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Compatibility import for the optional ROS Python package."""

try:
    from tf2_shm_ros_py import BroadcastMode, Buffer, TransformBroadcaster
except ModuleNotFoundError as error:
    if error.name != 'tf2_shm_ros_py':
        raise
    raise ImportError('Install the tf2_shm_ros_py ROS package to use tf2_shm.ros') from error

__all__ = ['BroadcastMode', 'Buffer', 'TransformBroadcaster']
