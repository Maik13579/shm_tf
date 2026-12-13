# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_broadcaster_preload LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_shm_core REQUIRED)

add_library(tf2_shm_broadcaster_preload SHARED src/preload.cpp)
# The hooks define both TF2 symbols locally. Keep libtf2_ros in the preload
# dependency scope even when a component loads its own TF2 dependencies locally.
target_link_libraries(tf2_shm_broadcaster_preload PRIVATE
  "-Wl,--push-state,--no-as-needed" tf2_ros::tf2_ros "-Wl,--pop-state"
  tf2_shm_core::tf2_shm_core ${CMAKE_DL_LIBS})
target_compile_options(tf2_shm_broadcaster_preload PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(tf2_shm_broadcaster_preload PROPERTIES CXX_VISIBILITY_PRESET hidden)
install(TARGETS tf2_shm_broadcaster_preload LIBRARY DESTINATION lib)
ament_export_libraries(tf2_shm_broadcaster_preload)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(tf2_msgs REQUIRED)
  add_executable(broadcaster_preload_scope_test test/scope_test.cpp)
  target_link_libraries(broadcaster_preload_scope_test PRIVATE ${CMAKE_DL_LIBS})
  ament_add_test(broadcaster_preload_scope_test
    COMMAND "$<TARGET_FILE:broadcaster_preload_scope_test>"
    ENV "LD_PRELOAD=$<TARGET_FILE:tf2_shm_broadcaster_preload>"
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 5)
  ament_add_gtest_executable(broadcaster_preload_test test/preload_test.cpp)
  target_link_libraries(broadcaster_preload_test rclcpp::rclcpp tf2_ros::tf2_ros
    tf2_shm_core::tf2_shm_core ${tf2_msgs_TARGETS})
  foreach(mode shm_then_tf tf_then_shm shm_only unmatched_caller no_edges bad_config)
    set(mode_env "${mode}")
    set(caller_env broadcaster_preload_test)
    set(edges_env "map:odom,odom:base_footprint")
    if(mode STREQUAL "unmatched_caller")
      set(mode_env shm_then_tf)
      set(caller_env libnot_the_test_publisher.so)
    elseif(mode STREQUAL "no_edges")
      set(mode_env shm_then_tf)
      set(edges_env "")
    elseif(mode STREQUAL "bad_config")
      set(mode_env shm_then_tf)
      set(edges_env "map:odom,typo:odom")
    endif()
    # Humble's GoogleTest helper derives the test name from the target.
    # Register each invocation explicitly to reuse the binary and keep separate results.
    set(test_name "broadcaster_preload_${mode}")
    set(result_file "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/${test_name}.gtest.xml")
    ament_add_test("${test_name}"
      COMMAND "$<TARGET_FILE:broadcaster_preload_test>" "--gtest_output=xml:${result_file}"
      RESULT_FILE "${result_file}"
      OUTPUT_FILE "${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_gtest/${test_name}.txt"
      TIMEOUT 20
      ENV
        "LD_PRELOAD=$<TARGET_FILE:tf2_shm_broadcaster_preload>"
        "TF2_SHM_BROADCAST_MODE=${mode_env}"
        "TF2_SHM_BROADCAST_EDGES=${edges_env}"
        "TF2_SHM_BROADCAST_CALLER=${caller_env}"
        "TF2_SHM_BROADCAST_TEST_MODE=${mode}")
    set_tests_properties("${test_name}" PROPERTIES
      REQUIRED_FILES "$<TARGET_FILE:broadcaster_preload_test>"
      LABELS gtest)
  endforeach()
endif()

ament_package()
