// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "parsers.hpp"

#include <array>
#include <optional>

namespace tf2_shm::model_detail
{
// YAML and JSON share units, defaults and rotation conventions.
struct Fields
{
  std::string parent, child;
  std::array<double, 3> xyz{};
  std::optional<std::array<double, 3>> rpy;
  std::optional<std::array<double, 4>> quaternion;

  // Keep the explicit spellings strict while letting orientation select by length.
  template<class Read3, class Read4>
  void rotation(const std::string & key, std::size_t count, Read3 read3, Read4 read4)
  {
    if (rpy || quaternion) {throw std::invalid_argument("Multiple rotation fields");}
    if (count == 3 && (key == "orientation" || key == "rpy")) {rpy = read3();}
    else if (count == 4 && (key == "orientation" || key == "quaternion")) {quaternion = read4();}
    else {throw std::invalid_argument("Invalid field or rotation length for '" + key + "'");}
  }

  TransformUpdate update() const
  {
    if (parent.empty() || child.empty()) {
      throw std::invalid_argument("Each transform requires parent and child");
    }
    Pose pose;
    pose.translation = {xyz[0], xyz[1], xyz[2]};
    if (rpy) {
      const auto & a = *rpy;
      pose.rotation = rotation_from_rpy(a[0], a[1], a[2]);
    } else if (quaternion) {
      const auto & q = *quaternion;
      pose.rotation = {q[3], q[0], q[1], q[2]};
    }
    return {parent, child, 0, pose, true};
  }
};
}  // namespace tf2_shm::model_detail
