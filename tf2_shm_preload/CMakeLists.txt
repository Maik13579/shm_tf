# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Install the C++ preload library and Python launcher.

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_preload)

find_package(ament_cmake REQUIRED)
find_package(rcl REQUIRED)
find_package(rosidl_typesupport_cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_shm_ros REQUIRED)

add_library(tf2_shm_preload SHARED src/preload.cpp src/async.cpp src/subscriptions.cpp)
target_link_libraries(tf2_shm_preload PRIVATE tf2::tf2 tf2_shm_ros::tf2_shm_ros
  rcl::rcl ${tf2_msgs_TARGETS} ${CMAKE_DL_LIBS})
target_compile_options(tf2_shm_preload PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS tf2_shm_preload LIBRARY DESTINATION lib)
ament_export_libraries(tf2_shm_preload)
install(PROGRAMS scripts/tf2_shm_python DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(message_filters REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(tf2_ros REQUIRED)
  add_executable(tf2_shm_test_preload_client test/client.cpp)
  target_link_libraries(tf2_shm_test_preload_client PRIVATE rclcpp::rclcpp tf2_ros::tf2_ros
    message_filters::message_filters ${geometry_msgs_TARGETS} ${tf2_msgs_TARGETS})
  ament_add_pytest_test(preload test/test_preload.py TIMEOUT 40
    ENV "TF2_SHM_PRELOAD_TEST_CLIENT=$<TARGET_FILE:tf2_shm_test_preload_client>")
  ament_add_pytest_test(python_preload test/test_python_preload.py TIMEOUT 40)
endif()

ament_package()
