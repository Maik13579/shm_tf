# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Build and export the ROS-independent shared memory library.

cmake_minimum_required(VERSION 3.16)
project(shm_tf_core VERSION 0.5.0 LANGUAGES C CXX)

option(SHM_TF_STANDALONE "Build without ament even if ROS 2 is available" OFF)
if(NOT SHM_TF_STANDALONE)
  find_package(ament_cmake QUIET)
endif()

if(ament_cmake_FOUND AND NOT SHM_TF_STANDALONE)
  set(core_install_libdir lib)
  set(core_install_includedir include/${PROJECT_NAME})
else()
  include(GNUInstallDirs)
  set(core_install_libdir "${CMAKE_INSTALL_LIBDIR}")
  set(core_install_includedir "${CMAKE_INSTALL_INCLUDEDIR}")
  option(BUILD_TESTING "Build the native tests with GoogleTest" OFF)
endif()

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)

add_library(shm_tf_core SHARED src/transform.cpp src/cancellation.cpp src/shared_memory.cpp src/futex_fallback.c src/ring.cpp src/graph.cpp src/registry.cpp src/buffer.cpp src/snapshots.cpp src/traversal.cpp src/velocity.cpp src/async_waiter.cpp)
target_sources(shm_tf_core PRIVATE src/direct_ring_writer.cpp src/transform_writer.cpp src/queue_worker.cpp src/graph_options.cpp)
set_source_files_properties(src/futex_fallback.c PROPERTIES COMPILE_OPTIONS -fasynchronous-unwind-tables)
target_compile_features(shm_tf_core PUBLIC cxx_std_17)
target_compile_options(shm_tf_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(shm_tf_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:${core_install_includedir}>")
# Resolve libc calls before the fallback helper enters its cancellation window.
target_link_options(shm_tf_core PRIVATE "LINKER:-z,now")
target_link_libraries(shm_tf_core PUBLIC Eigen3::Eigen Threads::Threads PRIVATE rt)
option(SHM_TF_ENABLE_TRACING "Build the optional LTTng userspace tracepoints" OFF)
if(SHM_TF_ENABLE_TRACING)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(LTTNG_UST REQUIRED IMPORTED_TARGET lttng-ust>=2.13)
  target_sources(shm_tf_core PRIVATE src/trace_provider.cpp)
  target_compile_definitions(shm_tf_core PUBLIC SHM_TF_ENABLE_TRACING)
  target_include_directories(shm_tf_core SYSTEM INTERFACE ${LTTNG_UST_INCLUDE_DIRS})
  target_link_libraries(shm_tf_core PRIVATE PkgConfig::LTTNG_UST)
endif()
install(TARGETS shm_tf_core EXPORT export_shm_tf_core
  LIBRARY DESTINATION "${core_install_libdir}")
install(DIRECTORY include/ DESTINATION "${core_install_includedir}")

if(ament_cmake_FOUND AND NOT SHM_TF_STANDALONE)
  ament_export_targets(export_shm_tf_core HAS_LIBRARY_TARGET)
  ament_export_dependencies(Eigen3 Threads)
else()
  include(CMakePackageConfigHelpers)
  set(core_config_dir "${core_install_libdir}/cmake/${PROJECT_NAME}")
  configure_package_config_file(cmake/shm_tf_coreConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/shm_tf_coreConfig.cmake"
    INSTALL_DESTINATION "${core_config_dir}")
  write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/shm_tf_coreConfigVersion.cmake"
    COMPATIBILITY SameMinorVersion)
  install(EXPORT export_shm_tf_core
    FILE shm_tf_coreTargets.cmake
    NAMESPACE shm_tf_core::
    DESTINATION "${core_config_dir}")
  install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/shm_tf_coreConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/shm_tf_coreConfigVersion.cmake"
    DESTINATION "${core_config_dir}")
endif()

if(BUILD_TESTING)
  if(ament_cmake_FOUND AND NOT SHM_TF_STANDALONE)
    find_package(ament_cmake_gtest REQUIRED)
    foreach(test_name ring_test buffer_test registry_test direct_ring_writer_test transform_writer_test)
      ament_add_gtest(${test_name} test/${test_name}.cpp)
      target_link_libraries(${test_name} shm_tf_core)
    endforeach()
  else()
    enable_testing()
    find_package(GTest REQUIRED)
    # CMake 3.16's FindGTest provides GTest::Main.
    set(gtest_main GTest::Main)
    if(TARGET GTest::gtest_main)
      set(gtest_main GTest::gtest_main)
    endif()
    foreach(test_name ring_test buffer_test registry_test direct_ring_writer_test transform_writer_test)
      add_executable(${test_name} test/${test_name}.cpp)
      target_link_libraries(${test_name} PRIVATE shm_tf_core ${gtest_main})
      add_test(NAME ${test_name} COMMAND ${test_name})
      set_tests_properties(${test_name} PROPERTIES TIMEOUT 60)
    endforeach()
  endif()
endif()
if(ament_cmake_FOUND AND NOT SHM_TF_STANDALONE)
  ament_package()
endif()
