// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Describe a velocity estimate obtained from retained transform poses.

#pragma once

#include "tf2_shm_core/transform.hpp"

namespace tf2_shm
{
struct VelocityResult
{
  Status status{Status::empty};
  Eigen::Vector3d linear{Eigen::Vector3d::Zero()};
  Eigen::Vector3d angular{Eigen::Vector3d::Zero()};
  Timestamp timestamp{};
  explicit operator bool() const noexcept {return status == Status::ok;}
};
}  // namespace tf2_shm
