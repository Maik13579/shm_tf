# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Build against an installed core from a separate CMake project.

cmake_minimum_required(VERSION 3.16)
project(shm_tf_install_consumer LANGUAGES CXX)

find_package(shm_tf_core CONFIG REQUIRED)
add_executable(install_consumer main.cpp)
target_link_libraries(install_consumer PRIVATE shm_tf_core::shm_tf_core)

enable_testing()
add_test(NAME install_consumer COMMAND install_consumer)
set_tests_properties(install_consumer PROPERTIES TIMEOUT 10)
