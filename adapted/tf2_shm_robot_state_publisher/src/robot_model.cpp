// SPDX-License-Identifier: Apache-2.0

#include "robot_model.hpp"

#include <kdl_parser/kdl_parser.hpp>
#if __has_include(<urdf/model.hpp>)
#include <urdf/model.hpp>
#else
#include <urdf/model.h>
#endif

#include "tf2_shm_core/registry.hpp"

#include <stdexcept>

namespace tf2_shm_robot_state_publisher
{
namespace
{
std::string frame_name(const std::string & prefix, const std::string & name)
{
  const auto frame = prefix + name;
  if (frame.empty() || frame.front() == '/' || frame.size() >= tf2_shm::frame_name_bytes) {
    throw std::invalid_argument("Invalid TF frame name: " + frame);
  }
  return frame;
}

std::string_view joint_type_name(int type)
{
  switch (type) {
    case urdf::Joint::CONTINUOUS: return "continuous";
    case urdf::Joint::REVOLUTE: return "revolute";
    case urdf::Joint::PRISMATIC: return "prismatic";
    default: return "unknown";
  }
}
}  // namespace

std::vector<DirectWriterEdge> direct_writer_edges(
  const std::string & description, const std::string & frame_prefix)
{
  urdf::Model urdf;
  KDL::Tree tree;
  if (!urdf.initString(description) || !kdl_parser::treeFromUrdfModel(urdf, tree)) {
    throw std::invalid_argument("Failed to parse robot_description as a URDF kinematic tree");
  }

  std::vector<DirectWriterEdge> edges;
  for (const auto & [name, joint] : urdf.joints_) {
    const auto segment = tree.getSegment(joint->child_link_name);
    if (segment == tree.getSegments().end()) {
      throw std::invalid_argument("No KDL segment for joint " + name);
    }
    // Rolling publishes KDL movable joints on /tf. Fixed and floating edges
    // have no direct ring reservation.
    if (GetTreeElementSegment(segment->second).getJoint().getType() != KDL::Joint::None) {
      edges.push_back({frame_name(frame_prefix, joint->parent_link_name),
        frame_name(frame_prefix, joint->child_link_name), name, joint_type_name(joint->type),
        joint->mimic ? joint->mimic->joint_name : std::string{}});
    }
  }
  return edges;
}
}  // namespace tf2_shm_robot_state_publisher
