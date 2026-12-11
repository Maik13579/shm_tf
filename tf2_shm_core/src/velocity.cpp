// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Evaluate TF2-style velocity from poses in a single reader snapshot.

#include "buffer_internal.hpp"

#include <algorithm>
#include <limits>

namespace tf2_shm::detail
{
VelocityResult velocity(Attempt & attempt, FrameId tracking, FrameId observation,
  FrameId reference, const Eigen::Vector3d & point, FrameId point_frame, Timestamp time,
  Buffer::Timeout interval)
{
  if (interval <= Buffer::Timeout::zero() || !point.allFinite()) {
    return {Status::invalid_argument};
  }
  const auto latest = attempt.lookup(observation, tracking, latest_time);
  if (!latest) {return {latest.status};}
  if (time == latest_time) {time = latest.timestamp;}
  const auto basis = attempt.lookup(reference, tracking, time);
  if (!basis) {return {basis.status};}
  const auto axes = attempt.lookup(reference, observation, time);
  if (!axes) {return {axes.status};}
  const auto point_pose = attempt.lookup(reference, point_frame, time);
  if (!point_pose) {return {point_pose.status};}
  if (!latest.timestamp) {
    // All-static paths use time zero for latest and have no velocity.
    return {Status::ok, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), time};
  }

  const auto width = static_cast<long double>(interval.count());
  const auto end = std::min(static_cast<long double>(time) + width / 2,
      static_cast<long double>(latest.timestamp));
  const auto start = end - width;
  if (start < std::numeric_limits<Timestamp>::min() || end <= start) {
    return {Status::past};
  }
  const auto first = attempt.evaluate(observation, tracking, static_cast<Timestamp>(start), false);
  if (!first) {return {first.status};}
  const auto last = attempt.evaluate(observation, tracking, static_cast<Timestamp>(end), false);
  if (!last) {return {last.status};}
  const auto seconds = static_cast<double>((end - start) * 1.0e-9L);
  const Eigen::AngleAxisd rotation(last.pose.rotation * first.pose.rotation.conjugate());
  const Eigen::Vector3d linear = (last.pose.translation - first.pose.translation) / seconds;
  const Eigen::Vector3d angular = rotation.axis() * (rotation.angle() / seconds);
  const Eigen::Vector3d angular_in_reference = axes.pose.rotation * angular;
  const Eigen::Vector3d point_offset = point_pose.pose.apply(point) - basis.pose.translation;
  // The finite difference tracks the moving origin. Shift it to the requested point.
  return {Status::ok, axes.pose.rotation * linear + angular_in_reference.cross(point_offset),
    angular_in_reference, static_cast<Timestamp>(start + width / 2)};
}
}  // namespace tf2_shm::detail
