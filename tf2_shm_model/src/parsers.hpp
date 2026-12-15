// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "tf2_shm_model/model.hpp"

namespace tf2_shm::model_detail
{
using Updates = std::vector<TransformUpdate>;
Updates parse_urdf(const std::string & text);
Updates parse_yaml(const std::string & text);
Updates parse_json(const std::string & text);

inline Eigen::Quaterniond rotation_from_rpy(double roll, double pitch, double yaw)
{
  return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
}
}  // namespace tf2_shm::model_detail
