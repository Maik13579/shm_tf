# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Install the C++ preload libraries and Python launcher.

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_preload)

find_package(ament_cmake REQUIRED)
find_package(rcl REQUIRED)
find_package(rosidl_typesupport_cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_shm_core REQUIRED)
find_package(tf2_shm_ros REQUIRED)

add_library(tf2_shm_preload SHARED src/preload.cpp src/async.cpp src/subscriptions.cpp)
target_link_libraries(tf2_shm_preload PRIVATE tf2::tf2 tf2_shm_ros::tf2_shm_ros
  rcl::rcl ${tf2_msgs_TARGETS} ${CMAKE_DL_LIBS})
target_compile_options(tf2_shm_preload PRIVATE -Wall -Wextra -Wpedantic)

add_library(tf2_shm_broadcaster_preload SHARED src/broadcaster.cpp)
# The hooks define both TF2 symbols locally. Keep libtf2_ros in the preload
# dependency scope even when a component loads its own TF2 dependencies locally.
target_link_libraries(tf2_shm_broadcaster_preload PRIVATE
  "-Wl,--push-state,--no-as-needed" tf2_ros::tf2_ros "-Wl,--pop-state"
  tf2_shm_core::tf2_shm_core ${CMAKE_DL_LIBS})
target_compile_options(tf2_shm_broadcaster_preload PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(tf2_shm_broadcaster_preload PROPERTIES CXX_VISIBILITY_PRESET hidden)

install(TARGETS tf2_shm_preload tf2_shm_broadcaster_preload LIBRARY DESTINATION lib)
ament_export_libraries(tf2_shm_preload)
install(PROGRAMS scripts/tf2_shm_python DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(message_filters REQUIRED)
  find_package(rclcpp REQUIRED)

  add_executable(tf2_shm_test_preload_client test/client.cpp)
  target_link_libraries(tf2_shm_test_preload_client PRIVATE rclcpp::rclcpp tf2_ros::tf2_ros
    message_filters::message_filters ${geometry_msgs_TARGETS} ${tf2_msgs_TARGETS})
  ament_add_pytest_test(preload test/test_preload.py TIMEOUT 40
    ENV "TF2_SHM_PRELOAD_TEST_CLIENT=$<TARGET_FILE:tf2_shm_test_preload_client>")
  ament_add_pytest_test(python_preload test/test_python_preload.py TIMEOUT 40)

  add_executable(broadcaster_preload_scope_test test/broadcaster_scope_test.cpp)
  target_link_libraries(broadcaster_preload_scope_test PRIVATE ${CMAKE_DL_LIBS})
  ament_add_test(broadcaster_preload_scope_test
    COMMAND "$<TARGET_FILE:broadcaster_preload_scope_test>"
    ENV "LD_PRELOAD=$<TARGET_FILE:tf2_shm_broadcaster_preload>"
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 5)
  ament_add_gtest_executable(broadcaster_preload_test test/broadcaster_test.cpp)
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
      set(edges_env "")
    elseif(mode STREQUAL "bad_config")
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
