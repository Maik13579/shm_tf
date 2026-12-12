# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_rviz)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_shm_ros REQUIRED)

add_library(tf2_shm_rviz SHARED src/shared_memory_transformer.cpp)
target_compile_features(tf2_shm_rviz PRIVATE cxx_std_17)
target_compile_options(tf2_shm_rviz PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(tf2_shm_rviz PRIVATE
  ${geometry_msgs_TARGETS} ${rcl_interfaces_TARGETS}
  pluginlib::pluginlib rclcpp::rclcpp rviz_common::rviz_common tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs tf2_ros::tf2_ros tf2_shm_ros::tf2_shm_ros)

pluginlib_export_plugin_description_file(rviz_common plugins.xml)
install(TARGETS tf2_shm_rviz LIBRARY DESTINATION lib)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(tf2_shm_core REQUIRED)
  ament_add_gtest(transformer_test test/transformer_test.cpp)
  target_link_libraries(transformer_test pluginlib::pluginlib
    rclcpp::rclcpp rviz_common::rviz_common tf2_shm_core::tf2_shm_core)
  add_dependencies(transformer_test tf2_shm_rviz)
endif()

ament_package()
