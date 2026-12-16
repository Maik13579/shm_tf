// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Share TF2 result conversion between the synchronous and asynchronous adapters.

#pragma once

#include "shm_tf_ros/buffer.hpp"

namespace shm_tf_ros::detail
{
geometry_msgs::msg::TransformStamped to_transform(
  const shm_tf::Result & result, const std::string & target, const std::string & source);
inline bool can_wait(shm_tf::Status status)
{
  using shm_tf::Status;
  return status == Status::empty || status == Status::future || status == Status::unknown_frame ||
         status == Status::disconnected || status == Status::busy ||
         status == Status::listener_unavailable;
}

bool valid_name(const std::string & name);
std::string frame_yaml(const shm_tf::Buffer & buffer, tf2::TimePoint current_time);
}  // namespace shm_tf_ros::detail
