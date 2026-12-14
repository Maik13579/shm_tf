# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_robot_state_publisher)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_shm_core REQUIRED)
find_package(urdf REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

# yaml-cpp 0.7 installs its target without a namespace.
if(TARGET yaml-cpp::yaml-cpp)
  set(yaml_cpp_target yaml-cpp::yaml-cpp)
else()
  set(yaml_cpp_target yaml-cpp)
endif()

add_library(robot_state_publisher_component SHARED
  src/robot_state_publisher.cpp src/direct_writer.cpp)
target_compile_features(robot_state_publisher_component PRIVATE cxx_std_17)
target_compile_options(robot_state_publisher_component PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(robot_state_publisher_component PRIVATE
  ${builtin_interfaces_TARGETS} ${geometry_msgs_TARGETS} ${rcl_interfaces_TARGETS}
  ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} kdl_parser::kdl_parser rclcpp::rclcpp
  rclcpp_components::component tf2_ros::tf2_ros tf2_shm_core::tf2_shm_core urdf::urdf)
rclcpp_components_register_node(robot_state_publisher_component
  PLUGIN "tf2_shm_robot_state_publisher::RobotStatePublisher"
  EXECUTABLE tf2_shm_robot_state_publisher)

add_executable(generate_direct_writers src/generate_direct_writers.cpp src/robot_model.cpp)
target_compile_features(generate_direct_writers PRIVATE cxx_std_17)
target_compile_options(generate_direct_writers PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(generate_direct_writers PRIVATE
  kdl_parser::kdl_parser tf2_shm_core::tf2_shm_core urdf::urdf ${yaml_cpp_target})

install(TARGETS robot_state_publisher_component LIBRARY DESTINATION lib)
install(TARGETS generate_direct_writers DESTINATION lib/${PROJECT_NAME})
install(FILES LICENSE LICENSE.robot_state_publisher README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(tf2_msgs REQUIRED)
  find_package(tf2_shm_ros REQUIRED)
  ament_add_gtest(robot_state_publisher_test test/robot_state_publisher_test.cpp)
  target_compile_definitions(robot_state_publisher_test PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/test/robot.urdf")
  target_link_libraries(robot_state_publisher_test robot_state_publisher_component
    ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${tf2_msgs_TARGETS}
    kdl_parser::kdl_parser rclcpp::rclcpp tf2_shm_ros::tf2_shm_ros urdf::urdf)
  ament_add_test(generate_direct_writers_test
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${CMAKE_COMMAND}"
      "-DGENERATOR=$<TARGET_FILE:generate_direct_writers>"
      "-DURDF=${CMAKE_CURRENT_SOURCE_DIR}/test/robot.urdf"
      -P "${CMAKE_CURRENT_SOURCE_DIR}/test/generate_direct_writers_test.cmake")
endif()

ament_package()
