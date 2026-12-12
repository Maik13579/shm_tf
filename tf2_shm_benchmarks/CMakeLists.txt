# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Build and install the TF benchmark tools.

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_benchmarks)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_shm_core REQUIRED)
find_package(tf2_shm_ros REQUIRED)

option(TF2_SHM_BENCH_NATIVE "Tune only benchmark executables for the local CPU" OFF)
foreach(executable micro system contention async)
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
target_link_libraries(tf2_shm_contention PRIVATE rclcpp::rclcpp tf2_ros::tf2_ros)
install(PROGRAMS scripts/run_system.py scripts/python_bench.py scripts/python_async.py scripts/plot.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()
