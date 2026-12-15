// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "parsers.hpp"

#include <urdf_parser/urdf_parser.h>

namespace tf2_shm::model_detail
{
Updates parse_urdf(const std::string & text)
{
  const auto robot = urdf::parseURDF(text);
  if (!robot) {throw std::invalid_argument("Expected an expanded URDF robot description");}
  Updates updates;
  for (const auto & entry : robot->joints_) {
    const auto & joint = *entry.second;
    if (joint.type != urdf::Joint::FIXED) {continue;}
    const auto & origin = joint.parent_to_joint_origin_transform;
    const auto & t = origin.position;
    const auto & q = origin.rotation;
    updates.push_back({joint.parent_link_name, joint.child_link_name, 0,
        {{q.w, q.x, q.y, q.z}, {t.x, t.y, t.z}}, true});
  }
  return updates;
}
}  // namespace tf2_shm::model_detail
