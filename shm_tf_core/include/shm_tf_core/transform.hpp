// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Define rigid poses, stored samples, and lookup results.

#pragma once

#include <Eigen/Geometry>
#include <cstdint>

namespace shm_tf
{
using FrameId = std::uint32_t;
using Timestamp = std::int64_t;
inline constexpr FrameId invalid_frame = 0;
inline constexpr Timestamp latest_time = 0;

/// Rigid pose mapping points from the source coordinate system to the target.
struct Pose
{
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};

  Pose operator*(const Pose & rhs) const;
  Pose inverse() const;
  Pose interpolate(const Pose & rhs, double fraction) const;
  Eigen::Vector3d apply(const Eigen::Vector3d & point) const;
  Eigen::Matrix4d matrix() const;
  /// Check finite translation and TF2's near-unit quaternion tolerance.
  bool valid() const;
  bool normalize();
};

struct Sample
{
  Timestamp timestamp{};
  FrameId parent{};
  Pose pose;
};

enum class Status
{
  ok, unknown_frame, disconnected, past, future, empty, busy, cycle,
  listener_unavailable, mapping_error, stale_handle, stopped, timeout, invalid_argument, wait_error, cancelled
};

const char * describe(Status status) noexcept;

struct Result
{
  Result(Status state = Status::empty, const Pose & transform = {}, Timestamp stamp = 0)
  : status(state), pose(transform), timestamp(stamp) {}

  Status status;
  Pose pose;
  Timestamp timestamp{};
  unsigned retries{};
  explicit operator bool() const noexcept {return status == Status::ok;}
};
}  // namespace shm_tf
