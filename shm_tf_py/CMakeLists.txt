# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Build the Python extension and its independent writer fixture.

cmake_minimum_required(VERSION 3.16)
project(shm_tf_py LANGUAGES CXX)

option(SHM_TF_STANDALONE "Build without ament even if ROS 2 is available" OFF)
if(NOT SHM_TF_STANDALONE)
  find_package(ament_cmake QUIET)
endif()
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
if(ament_cmake_FOUND AND NOT SHM_TF_STANDALONE)
  find_package(ament_cmake_python REQUIRED)
  find_package(pybind11_vendor REQUIRED)
  ament_get_python_install_dir(PYTHON_INSTALL_DIR)
  ament_python_install_package(shm_tf)
else()
  set(PYTHON_INSTALL_DIR "lib/python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}/site-packages"
    CACHE STRING "Python package directory relative to the install prefix")
  install(DIRECTORY shm_tf DESTINATION "${PYTHON_INSTALL_DIR}"
    FILES_MATCHING PATTERN "*.py" PATTERN "__pycache__" EXCLUDE)
endif()
find_package(pybind11 CONFIG REQUIRED)
find_package(shm_tf_core CONFIG REQUIRED)
option(SHM_TF_WITH_MODEL "Include the optional static model API" "${ament_cmake_FOUND}")
if(SHM_TF_WITH_MODEL)
  find_package(shm_tf_model CONFIG REQUIRED)
endif()

pybind11_add_module(_native NO_EXTRAS src/bindings.cpp src/writer_bindings.cpp)
target_link_libraries(_native PRIVATE shm_tf_core::shm_tf_core)
if(SHM_TF_WITH_MODEL)
  target_link_libraries(_native PRIVATE shm_tf_model::shm_tf_model)
  target_compile_definitions(_native PRIVATE SHM_TF_WITH_MODEL=1)
  install(FILES shm_tf_model.py DESTINATION "${PYTHON_INSTALL_DIR}")
endif()
target_compile_options(_native PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS _native LIBRARY DESTINATION "${PYTHON_INSTALL_DIR}/shm_tf")

if(ament_cmake_FOUND AND NOT SHM_TF_STANDALONE)
  if(BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    add_executable(shm_tf_test_writer test/writer.cpp)
    target_link_libraries(shm_tf_test_writer PRIVATE shm_tf_core::shm_tf_core)
    ament_add_pytest_test(python_buffer test/test_buffer.py TIMEOUT 40
      ENV "SHM_TF_TEST_WRITER=$<TARGET_FILE:shm_tf_test_writer>")
    ament_add_pytest_test(python_native_writer test/test_standalone.py TIMEOUT 20)
    if(SHM_TF_WITH_MODEL)
      ament_add_pytest_test(python_model test/test_model.py TIMEOUT 20)
    endif()
  endif()
  ament_package()
endif()
