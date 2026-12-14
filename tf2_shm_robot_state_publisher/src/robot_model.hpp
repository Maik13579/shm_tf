// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <string>
#include <string_view>
#include <vector>

namespace tf2_shm_robot_state_publisher
{
struct DirectWriterEdge
{
  std::string parent;
  std::string child;
  std::string joint_name;
  std::string_view joint_type;
  std::string mimic_source;
};

std::vector<DirectWriterEdge> direct_writer_edges(
  const std::string & description, const std::string & frame_prefix);
}  // namespace tf2_shm_robot_state_publisher
