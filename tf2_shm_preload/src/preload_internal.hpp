// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include <tf2_shm_ros/buffer.hpp>

namespace tf2_shm_preload
{
/// Each process selects one graph. Both sync and async lookups reuse its mappings.
const tf2_shm_ros::BufferOptions & options();
tf2_shm_ros::Buffer & reader();
}
