// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Share TF2 result conversion between the synchronous and asynchronous adapters.

#pragma once

#include "tf2_shm_ros/buffer.hpp"

namespace tf2_shm_ros::detail
{
geometry_msgs::msg::TransformStamped to_transform(
  const tf2_shm::Result & result, const std::string & target, const std::string & source);
bool valid_name(const std::string & name);
std::string frame_yaml(const tf2_shm::Buffer & buffer, tf2::TimePoint current_time);
}  // namespace tf2_shm_ros::detail
