// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Implement quaternion-based rigid pose operations and status labels.

#include "shm_tf_core/transform.hpp"

#include <cmath>

namespace shm_tf
{
Pose Pose::operator*(const Pose & rhs) const
{
  return {rotation * rhs.rotation, apply(rhs.translation)};
}

Pose Pose::inverse() const
{
  auto inverse_rotation = rotation.conjugate();
  return {inverse_rotation, inverse_rotation * -translation};
}

Pose Pose::interpolate(const Pose & rhs, double fraction) const
{
  return {rotation.slerp(fraction, rhs.rotation),
    (1.0 - fraction) * translation + fraction * rhs.translation};
}

Eigen::Vector3d Pose::apply(const Eigen::Vector3d & point) const
{
  return translation + rotation * point;
}

Eigen::Matrix4d Pose::matrix() const
{
  Eigen::Matrix4d result = Eigen::Matrix4d::Identity();
  result.topLeftCorner<3, 3>() = rotation.toRotationMatrix();
  result.topRightCorner<3, 1>() = translation;
  return result;
}

namespace
{
// Match TF2's near-unit input tolerance. Only the graph owner normalizes queued poses.
bool valid_pose(const Pose & pose, double squared_norm)
{
  return pose.translation.allFinite() && std::isfinite(squared_norm) &&
         std::abs(squared_norm - 1.0) < 0.01;
}
}  // namespace

bool Pose::valid() const
{
  return valid_pose(*this, rotation.squaredNorm());
}

bool Pose::normalize()
{
  const double squared_norm = rotation.squaredNorm();
  if (!valid_pose(*this, squared_norm)) {return false;}
  rotation.coeffs() /= std::sqrt(squared_norm);
  return true;
}

const char * describe(Status status) noexcept
{
  switch (status) {
    case Status::ok: return "success";
    case Status::unknown_frame: return "unknown frame";
    case Status::disconnected: return "disconnected frames";
    case Status::past: return "timestamp predates retained history";
    case Status::future: return "timestamp exceeds newest sample";
    case Status::empty: return "transform history is empty";
    case Status::busy: return "transform snapshot changed during lookup";
    case Status::cycle: return "cycle or maximum traversal depth exceeded";
    case Status::listener_unavailable: return "listener unavailable";
    case Status::mapping_error: return "shared memory unavailable or incompatible";
    case Status::stale_handle: return "frame handle belongs to a different graph snapshot";
    case Status::stopped: return "transform listener or client stopped";
    case Status::timeout: return "transform lookup timed out";
    case Status::invalid_argument: return "invalid argument";
    case Status::wait_error: return "futex wait failed";
    case Status::cancelled: return "transform lookup was cancelled";
  }
  return "unknown status";
}
}  // namespace shm_tf
