# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Build the C API with a private dependency on the native transform library.

cmake_minimum_required(VERSION 3.16)
project(shm_tf_c VERSION 0.7.0 LANGUAGES C CXX)

option(SHM_TF_STANDALONE "Build without ament even if ROS 2 is available" OFF)
if(NOT SHM_TF_STANDALONE)
  find_package(ament_cmake QUIET)
endif()

if(ament_cmake_FOUND AND NOT SHM_TF_STANDALONE)
  set(c_install_libdir lib)
  set(c_install_includedir include/${PROJECT_NAME})
else()
  include(GNUInstallDirs)
  set(c_install_libdir "${CMAKE_INSTALL_LIBDIR}")
  set(c_install_includedir "${CMAKE_INSTALL_INCLUDEDIR}")
  option(BUILD_TESTING "Build the C API tests" OFF)
endif()

find_package(shm_tf_core CONFIG REQUIRED)
option(SHM_TF_WITH_MODEL "Include the optional static model API" "${ament_cmake_FOUND}")
if(SHM_TF_WITH_MODEL)
  find_package(shm_tf_model CONFIG REQUIRED)
endif()
find_package(Threads REQUIRED)
add_library(shm_tf_c SHARED src/shm_tf.cpp src/reader.cpp src/inspection.cpp src/async.cpp src/pose.cpp)
target_link_libraries(shm_tf_c PRIVATE Threads::Threads)
target_link_libraries(shm_tf_c PRIVATE shm_tf_core::shm_tf_core)
target_compile_options(shm_tf_c PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(shm_tf_c PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:${c_install_includedir}>")
# Allow a standalone installation to resolve both libraries from one prefix.
set_target_properties(shm_tf_c PROPERTIES
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON
  VERSION "${PROJECT_VERSION}"
  SOVERSION "${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}"
  INSTALL_RPATH "$ORIGIN")

install(TARGETS shm_tf_c EXPORT export_shm_tf_c LIBRARY DESTINATION "${c_install_libdir}")
install(FILES include/shm_tf_c/shm_tf.h include/shm_tf_c/extended.h DESTINATION "${c_install_includedir}/shm_tf_c")
if(SHM_TF_WITH_MODEL)
  target_link_libraries(shm_tf_c PRIVATE shm_tf_model::shm_tf_model)
  target_compile_definitions(shm_tf_c PUBLIC SHM_TF_WITH_MODEL=1)
  install(FILES include/shm_tf_c/model.h DESTINATION "${c_install_includedir}/shm_tf_c")
endif()

if(BUILD_TESTING)
  if(ament_cmake_FOUND AND NOT SHM_TF_STANDALONE)
    find_package(ament_cmake_test REQUIRED)
  else()
    enable_testing()
  endif()
  foreach(test IN ITEMS c_api_test extended_test)
    add_executable(${test} test/${test}.c)
    target_compile_features(${test} PRIVATE c_std_99)
    target_compile_options(${test} PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(${test} PRIVATE shm_tf_c)
    if(ament_cmake_FOUND AND NOT SHM_TF_STANDALONE)
      ament_add_test(${test} COMMAND "$<TARGET_FILE:${test}>" TIMEOUT 20
        GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
    else()
      add_test(NAME ${test} COMMAND ${test})
      set_tests_properties(${test} PROPERTIES TIMEOUT 20)
    endif()
  endforeach()
endif()

if(ament_cmake_FOUND AND NOT SHM_TF_STANDALONE)
  ament_export_targets(export_shm_tf_c HAS_LIBRARY_TARGET)
  ament_package()
else()
  include(CMakePackageConfigHelpers)
  set(c_config_dir "${c_install_libdir}/cmake/${PROJECT_NAME}")
  configure_package_config_file(cmake/shm_tf_cConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/shm_tf_cConfig.cmake" INSTALL_DESTINATION "${c_config_dir}")
  write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/shm_tf_cConfigVersion.cmake"
    COMPATIBILITY SameMinorVersion)
  install(EXPORT export_shm_tf_c FILE shm_tf_cTargets.cmake NAMESPACE shm_tf_c::
    DESTINATION "${c_config_dir}")
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/shm_tf_cConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/shm_tf_cConfigVersion.cmake" DESTINATION "${c_config_dir}")
endif()
