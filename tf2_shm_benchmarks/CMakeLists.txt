# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Build and install the TF benchmark tools.

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_benchmarks)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(tf2_shm_core REQUIRED)
find_package(tf2_shm_client REQUIRED)
find_package(tf2_shm_ros REQUIRED)

option(TF2_SHM_BENCH_NATIVE "Tune only benchmark executables for the local CPU" OFF)
foreach(executable micro system contention async cloud transform_writer)
  add_executable(tf2_shm_${executable} src/${executable}.cpp)
  target_link_libraries(tf2_shm_${executable} PRIVATE tf2_shm_core::tf2_shm_core tf2::tf2)
  target_compile_options(tf2_shm_${executable} PRIVATE -Wall -Wextra -Wpedantic)
  if(TF2_SHM_BENCH_NATIVE)
    target_compile_options(tf2_shm_${executable} PRIVATE -march=native)
  endif()
  install(TARGETS tf2_shm_${executable} DESTINATION lib/${PROJECT_NAME})
endforeach()
target_sources(tf2_shm_system PRIVATE src/mobile_workload.cpp)
target_link_libraries(tf2_shm_system PRIVATE tf2_shm_ros::tf2_shm_ros ${tf2_msgs_TARGETS})
target_link_libraries(tf2_shm_async PRIVATE tf2_shm_ros::tf2_shm_ros ${tf2_msgs_TARGETS})
target_link_libraries(tf2_shm_cloud PRIVATE
  tf2_shm_ros::tf2_shm_ros ${sensor_msgs_TARGETS} ${tf2_msgs_TARGETS})
if(TARGET tf2_sensor_msgs::tf2_sensor_msgs)
  target_link_libraries(tf2_shm_cloud PRIVATE tf2_sensor_msgs::tf2_sensor_msgs)
else()
  # Older distributions export the headers without a CMake target.
  target_include_directories(tf2_shm_cloud SYSTEM PRIVATE ${tf2_sensor_msgs_INCLUDE_DIRS})
endif()
target_link_libraries(tf2_shm_contention PRIVATE rclcpp::rclcpp tf2_ros::tf2_ros)
# Separate binaries keep unused TF libraries out of the memory baseline.
foreach(mode empty direct service)
  add_executable(lookup_${mode} src/lookup_client.cpp)
  target_compile_features(lookup_${mode} PRIVATE cxx_std_17)
  target_compile_definitions(lookup_${mode} PRIVATE BENCH_${mode})
  target_link_libraries(lookup_${mode} PRIVATE rclcpp::rclcpp)
  install(TARGETS lookup_${mode} DESTINATION lib/${PROJECT_NAME})
endforeach()
target_link_libraries(lookup_direct PRIVATE tf2_shm_ros::tf2_shm_ros)
target_link_libraries(lookup_service PRIVATE tf2_shm_client::tf2_shm_client)
add_executable(delivery src/delivery.cpp)
target_link_libraries(delivery PRIVATE tf2_shm_ros::tf2_shm_ros)
target_compile_options(delivery PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS delivery DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/delivery_bench.py scripts/lookup_bench.py scripts/run_system.py
  scripts/python_bench.py scripts/python_async.py scripts/cloud_bench.py scripts/plot.py
  scripts/trace_summary.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(trace_summary test/test_trace_summary.py)
  ament_add_pytest_test(delivery_bench test/test_delivery_bench.py TIMEOUT 65)
endif()

ament_package()
