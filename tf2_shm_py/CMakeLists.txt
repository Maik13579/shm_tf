# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Build the Python extension and its independent writer fixture.

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_py LANGUAGES CXX)

option(TF2_SHM_STANDALONE "Build without ament even if ROS 2 is available" OFF)
if(NOT TF2_SHM_STANDALONE)
  find_package(ament_cmake QUIET)
endif()
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
if(ament_cmake_FOUND AND NOT TF2_SHM_STANDALONE)
  find_package(ament_cmake_python REQUIRED)
  find_package(pybind11_vendor REQUIRED)
  ament_get_python_install_dir(PYTHON_INSTALL_DIR)
  ament_python_install_package(tf2_shm)
else()
  set(PYTHON_INSTALL_DIR "lib/python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}/site-packages"
    CACHE STRING "Python package directory relative to the install prefix")
  install(DIRECTORY tf2_shm DESTINATION "${PYTHON_INSTALL_DIR}"
    FILES_MATCHING PATTERN "*.py" PATTERN "__pycache__" EXCLUDE)
endif()
find_package(pybind11 CONFIG REQUIRED)
find_package(tf2_shm_core CONFIG REQUIRED)
option(TF2_SHM_WITH_MODEL "Include the optional static model API" "${ament_cmake_FOUND}")
if(TF2_SHM_WITH_MODEL)
  find_package(tf2_shm_model CONFIG REQUIRED)
endif()

pybind11_add_module(_native NO_EXTRAS src/bindings.cpp src/writer_bindings.cpp)
target_link_libraries(_native PRIVATE tf2_shm_core::tf2_shm_core)
if(TF2_SHM_WITH_MODEL)
  target_link_libraries(_native PRIVATE tf2_shm_model::tf2_shm_model)
  target_compile_definitions(_native PRIVATE TF2_SHM_WITH_MODEL=1)
  install(FILES tf2_shm_model.py DESTINATION "${PYTHON_INSTALL_DIR}")
endif()
target_compile_options(_native PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS _native LIBRARY DESTINATION "${PYTHON_INSTALL_DIR}/tf2_shm")

if(ament_cmake_FOUND AND NOT TF2_SHM_STANDALONE)
  if(BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    add_executable(tf2_shm_test_writer test/writer.cpp)
    target_link_libraries(tf2_shm_test_writer PRIVATE tf2_shm_core::tf2_shm_core)
    ament_add_pytest_test(python_buffer test/test_buffer.py TIMEOUT 40
      ENV "TF2_SHM_TEST_WRITER=$<TARGET_FILE:tf2_shm_test_writer>")
    ament_add_pytest_test(python_native_writer test/test_standalone.py TIMEOUT 20)
    if(TF2_SHM_WITH_MODEL)
      ament_add_pytest_test(python_model test/test_model.py TIMEOUT 20)
    endif()
  endif()
  ament_package()
endif()
