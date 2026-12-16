// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Describe a velocity estimate obtained from retained transform poses.

#pragma once

#include "shm_tf_core/transform.hpp"

namespace shm_tf
{
struct VelocityResult
{
  Status status{Status::empty};
  Eigen::Vector3d linear{Eigen::Vector3d::Zero()};
  Eigen::Vector3d angular{Eigen::Vector3d::Zero()};
  Timestamp timestamp{};
  explicit operator bool() const noexcept {return status == Status::ok;}
};
}  // namespace shm_tf
