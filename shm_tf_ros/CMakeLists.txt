# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Build and export the ROS wrapper, listener, and component registration.

cmake_minimum_required(VERSION 3.16)
project(shm_tf_ros)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(shm_tf_core REQUIRED)
find_package(shm_tf_model CONFIG REQUIRED)
find_package(shm_tf_interfaces REQUIRED)

add_library(shm_tf_ros SHARED src/buffer.cpp src/async_buffer.cpp src/frame_graph.cpp src/listener.cpp)
target_sources(shm_tf_ros PRIVATE src/compatible_buffer.cpp src/transform_broadcaster.cpp)
target_compile_features(shm_tf_ros PUBLIC cxx_std_17)
# TF2 0.47 made BufferCore's callback protected and removed its public result enum.
if(tf2_VERSION VERSION_GREATER_EQUAL "0.47.0")
  target_compile_definitions(shm_tf_ros PUBLIC SHM_TF_ROS_PRIVATE_TF2_CALLBACK)
endif()
target_compile_options(shm_tf_ros PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(shm_tf_ros PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(shm_tf_ros PUBLIC
  rclcpp::rclcpp tf2_ros::tf2_ros shm_tf_core::shm_tf_core
  ${geometry_msgs_TARGETS} ${tf2_msgs_TARGETS}
  PRIVATE rclcpp_components::component tf2::tf2 shm_tf_model::shm_tf_model
  ${rcl_interfaces_TARGETS} ${diagnostic_msgs_TARGETS})
rclcpp_components_register_nodes(shm_tf_ros "shm_tf_ros::Listener")

# Keep service type support out of processes that only use the direct buffer.
add_library(shm_tf_lookup_provider_component SHARED src/lookup_provider.cpp)
target_link_libraries(shm_tf_lookup_provider_component PRIVATE shm_tf_ros rclcpp_components::component
  ${shm_tf_interfaces_TARGETS} ${rcl_interfaces_TARGETS})
target_compile_options(shm_tf_lookup_provider_component PRIVATE -Wall -Wextra -Wpedantic)
rclcpp_components_register_node(shm_tf_lookup_provider_component
  PLUGIN "shm_tf_ros::LookupProvider" EXECUTABLE shm_tf_lookup_provider)
install(TARGETS shm_tf_lookup_provider_component LIBRARY DESTINATION lib)

add_executable(shm_tf_listener src/main.cpp)
target_link_libraries(shm_tf_listener PRIVATE shm_tf_ros)
add_executable(shm_tf_echo src/echo.cpp)
target_link_libraries(shm_tf_echo PRIVATE shm_tf_core::shm_tf_core)
install(TARGETS shm_tf_listener shm_tf_echo DESTINATION lib/${PROJECT_NAME})
install(TARGETS shm_tf_ros EXPORT export_shm_tf_ros LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_shm_tf_ros HAS_LIBRARY_TARGET)
ament_export_dependencies(geometry_msgs rclcpp tf2_msgs tf2_ros shm_tf_core)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(lookup_provider_test test/test_lookup_provider.py TIMEOUT 40
    ENV PYTHONDONTWRITEBYTECODE=1 "SHM_TF_PROVIDER=$<TARGET_FILE:shm_tf_lookup_provider>")
  ament_add_pytest_test(distributed_launch_test test/test_distributed_launch.py TIMEOUT 60
    ENV PYTHONDONTWRITEBYTECODE=1)
  ament_add_gtest(compatibility_test test/compatibility_test.cpp)
  target_link_libraries(compatibility_test shm_tf_ros tf2::tf2)
  ament_add_gtest(timed_lookup_test test/timed_lookup_test.cpp)
  target_link_libraries(timed_lookup_test shm_tf_ros tf2::tf2)
  ament_add_gtest(listener_config_test test/listener_config_test.cpp)
  target_link_libraries(listener_config_test shm_tf_ros shm_tf_model::shm_tf_model)
  ament_add_gtest(transform_broadcaster_test test/transform_broadcaster_test.cpp)
  target_link_libraries(transform_broadcaster_test shm_tf_ros)
  target_compile_definitions(listener_config_test PRIVATE
    SHM_TF_LISTENER_MODELS="${CMAKE_CURRENT_SOURCE_DIR}/test/"
    SHM_TF_LISTENER_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/listener.yaml")
  find_package(message_filters REQUIRED)
  find_package(laser_geometry REQUIRED)
  find_package(rclcpp_lifecycle REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(tf2_geometry_msgs REQUIRED)
  ament_add_gtest(compatible_buffer_test test/compatible_buffer_test.cpp)
  target_link_libraries(compatible_buffer_test shm_tf_ros laser_geometry::laser_geometry
    message_filters::message_filters rclcpp_lifecycle::rclcpp_lifecycle
    tf2_geometry_msgs::tf2_geometry_msgs ${sensor_msgs_TARGETS})
  ament_add_gtest(async_compatibility_test test/async_compatibility_test.cpp)
  target_link_libraries(async_compatibility_test shm_tf_ros message_filters::message_filters)
endif()
ament_package()
