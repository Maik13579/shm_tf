# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Build against an installed core from a separate CMake project.

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_install_consumer LANGUAGES CXX)

find_package(tf2_shm_core CONFIG REQUIRED)
add_executable(install_consumer main.cpp)
target_link_libraries(install_consumer PRIVATE tf2_shm_core::tf2_shm_core)

enable_testing()
add_test(NAME install_consumer COMMAND install_consumer)
set_tests_properties(install_consumer PROPERTIES TIMEOUT 10)
