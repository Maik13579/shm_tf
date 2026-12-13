# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Install the optional ROS wrapper for the native Python client.

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_ros_py LANGUAGES NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(tf2_shm_ros_py)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  set(writer_fixture "TF2_SHM_TEST_WRITER=${CMAKE_CURRENT_SOURCE_DIR}/test/writer.py")
  ament_add_pytest_test(python_ros_buffer test/test_ros_buffer.py TIMEOUT 40
    ENV "${writer_fixture}")
  ament_add_pytest_test(python_cloud_transform test/test_cloud_transform.py TIMEOUT 30
    ENV "${writer_fixture}")
  ament_add_pytest_test(python_transform_broadcaster test/test_transform_broadcaster.py TIMEOUT 30)
endif()

ament_package()
