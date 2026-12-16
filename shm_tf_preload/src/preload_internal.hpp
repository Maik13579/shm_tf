// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include <shm_tf_ros/buffer.hpp>

namespace shm_tf_preload
{
/// Each process selects one graph. Both sync and async lookups reuse its mappings.
const shm_tf_ros::BufferOptions & options();
shm_tf_ros::Buffer & reader();
}
