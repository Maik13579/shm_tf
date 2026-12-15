# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Build the C API with a private dependency on the native transform library.

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_c VERSION 0.5.0 LANGUAGES C CXX)

option(TF2_SHM_STANDALONE "Build without ament even if ROS 2 is available" OFF)
if(NOT TF2_SHM_STANDALONE)
  find_package(ament_cmake QUIET)
endif()

if(ament_cmake_FOUND AND NOT TF2_SHM_STANDALONE)
  set(c_install_libdir lib)
  set(c_install_includedir include/${PROJECT_NAME})
else()
  include(GNUInstallDirs)
  set(c_install_libdir "${CMAKE_INSTALL_LIBDIR}")
  set(c_install_includedir "${CMAKE_INSTALL_INCLUDEDIR}")
  option(BUILD_TESTING "Build the C API tests" OFF)
endif()

find_package(tf2_shm_core CONFIG REQUIRED)
option(TF2_SHM_WITH_MODEL "Include the optional static model API" "${ament_cmake_FOUND}")
if(TF2_SHM_WITH_MODEL)
  find_package(tf2_shm_model CONFIG REQUIRED)
endif()
find_package(Threads REQUIRED)
add_library(tf2_shm_c SHARED src/tf2_shm.cpp src/reader.cpp src/inspection.cpp src/async.cpp src/pose.cpp)
target_link_libraries(tf2_shm_c PRIVATE Threads::Threads)
target_link_libraries(tf2_shm_c PRIVATE tf2_shm_core::tf2_shm_core)
target_compile_options(tf2_shm_c PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(tf2_shm_c PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:${c_install_includedir}>")
# Allow a standalone installation to resolve both libraries from one prefix.
set_target_properties(tf2_shm_c PROPERTIES
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON
  VERSION "${PROJECT_VERSION}"
  SOVERSION "${PROJECT_VERSION_MAJOR}"
  INSTALL_RPATH "$ORIGIN")

install(TARGETS tf2_shm_c EXPORT export_tf2_shm_c LIBRARY DESTINATION "${c_install_libdir}")
install(FILES include/tf2_shm_c/tf2_shm.h include/tf2_shm_c/extended.h DESTINATION "${c_install_includedir}/tf2_shm_c")
if(TF2_SHM_WITH_MODEL)
  target_link_libraries(tf2_shm_c PRIVATE tf2_shm_model::tf2_shm_model)
  target_compile_definitions(tf2_shm_c PUBLIC TF2_SHM_WITH_MODEL=1)
  install(FILES include/tf2_shm_c/model.h DESTINATION "${c_install_includedir}/tf2_shm_c")
endif()

if(BUILD_TESTING)
  if(ament_cmake_FOUND AND NOT TF2_SHM_STANDALONE)
    find_package(ament_cmake_test REQUIRED)
  else()
    enable_testing()
  endif()
  foreach(test IN ITEMS c_api_test extended_test)
    add_executable(${test} test/${test}.c)
    target_compile_features(${test} PRIVATE c_std_99)
    target_compile_options(${test} PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(${test} PRIVATE tf2_shm_c)
    if(ament_cmake_FOUND AND NOT TF2_SHM_STANDALONE)
      ament_add_test(${test} COMMAND "$<TARGET_FILE:${test}>" TIMEOUT 20
        GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
    else()
      add_test(NAME ${test} COMMAND ${test})
      set_tests_properties(${test} PROPERTIES TIMEOUT 20)
    endif()
  endforeach()
endif()

if(ament_cmake_FOUND AND NOT TF2_SHM_STANDALONE)
  ament_export_targets(export_tf2_shm_c HAS_LIBRARY_TARGET)
  ament_package()
else()
  include(CMakePackageConfigHelpers)
  set(c_config_dir "${c_install_libdir}/cmake/${PROJECT_NAME}")
  configure_package_config_file(cmake/tf2_shm_cConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/tf2_shm_cConfig.cmake" INSTALL_DESTINATION "${c_config_dir}")
  write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/tf2_shm_cConfigVersion.cmake"
    COMPATIBILITY SameMinorVersion)
  install(EXPORT export_tf2_shm_c FILE tf2_shm_cTargets.cmake NAMESPACE tf2_shm_c::
    DESTINATION "${c_config_dir}")
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/tf2_shm_cConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/tf2_shm_cConfigVersion.cmake" DESTINATION "${c_config_dir}")
endif()
