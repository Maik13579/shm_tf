# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_gz_bridge)

find_package(ament_cmake REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(ros_gz_bridge REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_shm_ros REQUIRED)

# The upstream target exports the matching Gazebo Transport and Msgs libraries.
add_library(gz_bridge_component SHARED src/gz_bridge.cpp)
target_compile_features(gz_bridge_component PUBLIC cxx_std_17)
target_compile_options(gz_bridge_component PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(gz_bridge_component
  PUBLIC rclcpp::rclcpp ros_gz_bridge::ros_gz_bridge
  PRIVATE rclcpp_components::component tf2_shm_ros::tf2_shm_ros
  ${rcl_interfaces_TARGETS} ${tf2_msgs_TARGETS})
rclcpp_components_register_node(gz_bridge_component
  PLUGIN "tf2_shm_gz_bridge::GzBridge" EXECUTABLE tf2_shm_gz_bridge)
install(TARGETS gz_bridge_component LIBRARY DESTINATION lib)
install(FILES LICENSE LICENSE.ros_gz_bridge README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(tf2_shm_core REQUIRED)
  ament_add_gtest(gz_bridge_test test/gz_bridge_test.cpp TIMEOUT 60)
  target_link_libraries(gz_bridge_test gz_bridge_component tf2_shm_core::tf2_shm_core
    ${tf2_msgs_TARGETS})
endif()

ament_package()
