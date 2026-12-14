# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_controllers)

find_package(ament_cmake REQUIRED)

find_package(controller_interface REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rcpputils REQUIRED)
find_package(tf2_shm_core REQUIRED)

add_library(${PROJECT_NAME} SHARED src/controllers.cpp src/odometry_writer.cpp)
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_17)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(${PROJECT_NAME} PRIVATE
  controller_interface::controller_interface pluginlib::pluginlib
  rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle rcpputils::rcpputils
  tf2_shm_core::tf2_shm_core ${nav_msgs_TARGETS})

set(controllers
    ackermann_steering_controller
    bicycle_steering_controller
    diff_drive_controller
    mecanum_drive_controller
    tricycle_steering_controller)

# ros2_control 2.x has no omni-wheel plugin and uses a different base for differential drive.
if(controller_interface_VERSION VERSION_LESS 3)
  add_compile_definitions(TF2_SHM_CONTROL_V2)
  pluginlib_export_plugin_description_file(controller_interface diff_drive_v2.xml)
else()
  list(APPEND controllers omni_wheel_drive_controller)
  pluginlib_export_plugin_description_file(controller_interface drive_controllers.xml)
endif()
foreach(controller IN LISTS controllers)
  find_package(${controller} REQUIRED)
  target_link_libraries(${PROJECT_NAME} PRIVATE ${controller}::${controller})
endforeach()

pluginlib_export_plugin_description_file(controller_interface controllers.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(FILES README.md LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(hardware_interface REQUIRED)
  ament_add_gtest(controllers_test test/controllers_test.cpp)
  target_compile_features(controllers_test PRIVATE cxx_std_17)
  target_link_libraries(controllers_test
    controller_interface::controller_interface hardware_interface::hardware_interface
    pluginlib::pluginlib rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle
    tf2_shm_core::tf2_shm_core)
endif()

ament_package()
