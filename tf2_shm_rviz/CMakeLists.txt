# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_rviz)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(laser_geometry REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_default_plugins REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_shm_ros REQUIRED)
find_package(urdf REQUIRED)

add_library(tf2_shm_rviz SHARED
  src/shared_memory_transformer.cpp
  src/displays/frame_info.cpp
  src/displays/frame_selection_handler.cpp
  src/displays/laser_scan_display.cpp
  src/displays/laser_scan_projection.cpp
  src/displays/robot_model_display.cpp
  src/displays/tf_display.cpp)
set_target_properties(tf2_shm_rviz PROPERTIES AUTOMOC ON)
target_compile_features(tf2_shm_rviz PRIVATE cxx_std_17)
target_compile_options(tf2_shm_rviz PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(tf2_shm_rviz PRIVATE
  ${geometry_msgs_TARGETS} ${rcl_interfaces_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS}
  laser_geometry::laser_geometry rviz_default_plugins::rviz_default_plugins
  rviz_rendering::rviz_rendering urdf::urdf
  pluginlib::pluginlib rclcpp::rclcpp rviz_common::rviz_common tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs tf2_ros::tf2_ros tf2_shm_ros::tf2_shm_ros)

pluginlib_export_plugin_description_file(rviz_common plugins.xml)
pluginlib_export_plugin_description_file(rviz_common displays.xml)
install(TARGETS tf2_shm_rviz LIBRARY DESTINATION lib)
install(DIRECTORY config icons licenses DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(tf2_shm_core REQUIRED)
  ament_add_gtest(transformer_test test/transformer_test.cpp)
  target_link_libraries(transformer_test pluginlib::pluginlib
    rclcpp::rclcpp rviz_common::rviz_common tf2_shm_core::tf2_shm_core)
  add_dependencies(transformer_test tf2_shm_rviz)
  ament_add_gtest(displays_test test/displays_test.cpp src/displays/laser_scan_projection.cpp)
  target_link_libraries(displays_test pluginlib::pluginlib rviz_common::rviz_common
    tf2_shm_core::tf2_shm_core tf2_shm_ros::tf2_shm_ros laser_geometry::laser_geometry
    tf2_geometry_msgs::tf2_geometry_msgs)
  add_dependencies(displays_test tf2_shm_rviz)
endif()

ament_package()
