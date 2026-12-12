# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Build and export the ROS-independent shared memory library.

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_core VERSION 0.1.0 LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)

add_library(tf2_shm_core SHARED src/transform.cpp src/cancellation.cpp src/shared_memory.cpp src/futex_fallback.c src/ring.cpp src/graph.cpp src/registry.cpp src/buffer.cpp src/snapshots.cpp src/traversal.cpp src/velocity.cpp src/async_waiter.cpp)
set_source_files_properties(src/futex_fallback.c PROPERTIES COMPILE_OPTIONS -fasynchronous-unwind-tables)
target_compile_features(tf2_shm_core PUBLIC cxx_std_17)
target_compile_options(tf2_shm_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(tf2_shm_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
# Resolve libc calls before the fallback helper enters its cancellation window.
target_link_options(tf2_shm_core PRIVATE "LINKER:-z,now")
target_link_libraries(tf2_shm_core PUBLIC Eigen3::Eigen Threads::Threads PRIVATE rt)
option(TF2_SHM_ENABLE_TRACING "Build the optional LTTng userspace tracepoints" OFF)
if(TF2_SHM_ENABLE_TRACING)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(LTTNG_UST REQUIRED IMPORTED_TARGET lttng-ust>=2.13)
  target_sources(tf2_shm_core PRIVATE src/trace_provider.cpp)
  target_compile_definitions(tf2_shm_core PUBLIC TF2_SHM_ENABLE_TRACING)
  target_include_directories(tf2_shm_core SYSTEM INTERFACE ${LTTNG_UST_INCLUDE_DIRS})
  target_link_libraries(tf2_shm_core PRIVATE PkgConfig::LTTNG_UST)
endif()
install(TARGETS tf2_shm_core EXPORT export_tf2_shm_core LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_tf2_shm_core HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 Threads)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(ring_test test/ring_test.cpp)
  target_link_libraries(ring_test tf2_shm_core)
  ament_add_gtest(buffer_test test/buffer_test.cpp)
  target_link_libraries(buffer_test tf2_shm_core)
  ament_add_gtest(registry_test test/registry_test.cpp)
  target_link_libraries(registry_test tf2_shm_core)
endif()
ament_package()
