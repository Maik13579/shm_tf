# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_robot_localization)

find_package(ament_cmake REQUIRED)
find_package(angles REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(robot_localization REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_shm_core REQUIRED)
find_package(tf2_shm_ros REQUIRED)

add_library(shm_filters SHARED src/components.cpp src/filter.cpp src/periodic_update.cpp)
set_target_properties(shm_filters PROPERTIES OUTPUT_NAME ${PROJECT_NAME})
target_compile_features(shm_filters PUBLIC cxx_std_17)
target_compile_options(shm_filters PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(shm_filters PUBLIC src)
target_link_libraries(shm_filters PRIVATE rclcpp_components::component)
target_link_libraries(shm_filters PUBLIC
  angles::angles diagnostic_updater::diagnostic_updater rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle
  tf2::tf2 tf2_geometry_msgs::tf2_geometry_msgs tf2_ros::tf2_ros
  tf2_shm_core::tf2_shm_core tf2_shm_ros::tf2_shm_ros
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_srvs_TARGETS})
if(TARGET robot_localization::rl_lib)
  target_link_libraries(shm_filters PUBLIC robot_localization::rl_lib)
else()
  # Earlier releases export library names and include paths only.
  target_include_directories(shm_filters SYSTEM PUBLIC ${robot_localization_INCLUDE_DIRS})
  target_link_libraries(shm_filters PUBLIC ${robot_localization_LIBRARIES})
endif()

# Detect the installed API, including backports, without depending on ROS_DISTRO.
find_file(rl_header robot_localization/ros_filter.hpp PATHS ${robot_localization_INCLUDE_DIRS}
  NO_DEFAULT_PATH REQUIRED)
file(READ "${rl_header}" rl_api)
if(rl_api MATCHES "on_activate")
  target_compile_definitions(shm_filters PUBLIC TF2_SHM_RL_LIFECYCLE)
endif()
if(rl_api MATCHES "differentiateMeasurements")
  target_compile_definitions(shm_filters PRIVATE TF2_SHM_RL_DIFFERENTIATE)
endif()
if(rl_api MATCHES "tf_timeout_odom_bl_")
  target_compile_definitions(shm_filters PRIVATE TF2_SHM_RL_ODOM_TIMEOUT)
endif()

# Generate the standalone entry points from the same factories used by containers.
rclcpp_components_register_node(shm_filters
  PLUGIN "tf2_shm_robot_localization::Ekf" EXECUTABLE ekf_node)
rclcpp_components_register_node(shm_filters
  PLUGIN "tf2_shm_robot_localization::Ukf" EXECUTABLE ukf_node)
install(TARGETS shm_filters LIBRARY DESTINATION lib)
install(FILES LICENSE LICENSE.robot_localization NOTICE.robot_localization README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(composition_interfaces REQUIRED)
  find_package(lifecycle_msgs REQUIRED)
  find_package(tf2_msgs REQUIRED)
  ament_add_gtest(filter_test test/filter_test.cpp TIMEOUT 120)
  target_link_libraries(filter_test shm_filters ${tf2_msgs_TARGETS})

  # Load from the installed component index, as a real container would.
  ament_add_gtest(component_test test/component_test.cpp TIMEOUT 90
    APPEND_ENV "AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}")
  target_link_libraries(component_test rclcpp::rclcpp rclcpp_components::component_manager
    tf2_shm_core::tf2_shm_core ${composition_interfaces_TARGETS} ${lifecycle_msgs_TARGETS}
    ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS})
  if(rl_api MATCHES "on_activate")
    target_compile_definitions(component_test PRIVATE TF2_SHM_RL_LIFECYCLE)
  endif()
endif()

ament_package()
