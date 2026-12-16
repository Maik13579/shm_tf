# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(shm_tf_bridge)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(shm_tf_core REQUIRED)

# Keep the writer independent of ROS nodes, executors and plugin registration.
add_library(writer SHARED src/writer.cpp)
set_target_properties(writer PROPERTIES OUTPUT_NAME shm_tf_bridge)
target_compile_features(writer PUBLIC cxx_std_17)
target_compile_options(writer PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(writer PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(writer PUBLIC shm_tf_core::shm_tf_core
  ${builtin_interfaces_TARGETS} ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS})
install(TARGETS writer EXPORT export_shm_tf_bridge LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_shm_tf_bridge HAS_LIBRARY_TARGET)
ament_export_dependencies(builtin_interfaces geometry_msgs nav_msgs shm_tf_core)

add_library(shm_tf_bridge_components SHARED src/components.cpp)
target_compile_options(shm_tf_bridge_components PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(shm_tf_bridge_components PRIVATE writer rclcpp::rclcpp
  rclcpp_components::component ${rcl_interfaces_TARGETS})
rclcpp_components_register_node(shm_tf_bridge_components
  PLUGIN "shm_tf_bridge::OdometryBridge" EXECUTABLE odometry_bridge)
rclcpp_components_register_node(shm_tf_bridge_components
  PLUGIN "shm_tf_bridge::PoseStampedBridge" EXECUTABLE pose_stamped_bridge)
rclcpp_components_register_node(shm_tf_bridge_components
  PLUGIN "shm_tf_bridge::PoseWithCovarianceStampedBridge" EXECUTABLE pose_with_covariance_stamped_bridge)
rclcpp_components_register_node(shm_tf_bridge_components
  PLUGIN "shm_tf_bridge::TransformStampedBridge" EXECUTABLE transform_stamped_bridge)
rclcpp_components_register_node(shm_tf_bridge_components
  PLUGIN "shm_tf_bridge::PoseBridge" EXECUTABLE pose_bridge)
rclcpp_components_register_node(shm_tf_bridge_components
  PLUGIN "shm_tf_bridge::PoseWithCovarianceBridge" EXECUTABLE pose_with_covariance_bridge)
rclcpp_components_register_node(shm_tf_bridge_components
  PLUGIN "shm_tf_bridge::TransformBridge" EXECUTABLE transform_bridge)
install(TARGETS shm_tf_bridge_components LIBRARY DESTINATION lib)
install(FILES LICENSE README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(composition_interfaces REQUIRED)
  find_package(rosgraph_msgs REQUIRED)
  ament_add_gtest(writer_test test/writer_test.cpp)
  target_link_libraries(writer_test writer)
  ament_add_gtest(component_test test/component_test.cpp TIMEOUT 90
    APPEND_ENV "AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}")
  target_link_libraries(component_test writer rclcpp::rclcpp
    rclcpp_components::component_manager ${composition_interfaces_TARGETS} ${rosgraph_msgs_TARGETS})
endif()

ament_package()
