# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Build the Python extension and its independent writer fixture.

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_py)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11_vendor REQUIRED)
find_package(pybind11 CONFIG REQUIRED)
find_package(tf2_shm_core REQUIRED)
ament_get_python_install_dir(PYTHON_INSTALL_DIR)
ament_python_install_package(tf2_shm)

pybind11_add_module(_native NO_EXTRAS src/bindings.cpp)
target_link_libraries(_native PRIVATE tf2_shm_core::tf2_shm_core)
target_compile_options(_native PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS _native LIBRARY DESTINATION "${PYTHON_INSTALL_DIR}/tf2_shm")

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  add_executable(tf2_shm_test_writer test/writer.cpp)
  target_link_libraries(tf2_shm_test_writer PRIVATE tf2_shm_core::tf2_shm_core)
  ament_add_pytest_test(python_buffer test/test_buffer.py TIMEOUT 40
    ENV "TF2_SHM_TEST_WRITER=$<TARGET_FILE:tf2_shm_test_writer>")
  ament_add_pytest_test(python_cloud_transform test/test_cloud_transform.py TIMEOUT 30
    ENV "TF2_SHM_TEST_WRITER=$<TARGET_FILE:tf2_shm_test_writer>")
endif()
ament_package()
