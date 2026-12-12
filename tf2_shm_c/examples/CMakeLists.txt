# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Compile a C-only consumer against the installed package.

cmake_minimum_required(VERSION 3.16)
project(tf2_shm_c_example LANGUAGES C)

find_package(tf2_shm_c CONFIG REQUIRED)
add_executable(read_pose read_pose.c)
target_compile_features(read_pose PRIVATE c_std_99)
target_link_libraries(read_pose PRIVATE tf2_shm_c::tf2_shm_c)
