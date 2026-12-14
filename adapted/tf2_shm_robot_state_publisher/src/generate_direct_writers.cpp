// SPDX-License-Identifier: Apache-2.0

#include "robot_model.hpp"

#include <yaml-cpp/yaml.h>

#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <string_view>

namespace
{
constexpr auto usage =
  "Usage: generate_direct_writers URDF [--frame-prefix PREFIX] [--listener-node NAME]\n"
  "Write a tf2_shm listener ROS parameter file to stdout.\n";

void write_config(const std::vector<tf2_shm_robot_state_publisher::DirectWriterEdge> & edges,
  const std::string & listener)
{
  YAML::Emitter yaml;
  yaml << YAML::BeginMap << YAML::Key << YAML::DoubleQuoted << listener <<
    YAML::Value << YAML::BeginMap << YAML::Key << "ros__parameters" <<
    YAML::Value << YAML::BeginMap;
  if (!edges.empty()) {
    yaml << YAML::Key << "buffer" << YAML::Value << YAML::BeginMap <<
      YAML::Key << "direct_writers" << YAML::Value << YAML::BeginMap;
    for (const auto & edge : edges) {
      auto comment = "joint " + edge.joint_name + " (" + std::string(edge.joint_type) + ")";
      if (!edge.mimic_source.empty()) {
        comment += ", mimics " + edge.mimic_source;
      }
      yaml << YAML::Key << YAML::DoubleQuoted << edge.child <<
        YAML::Value << YAML::DoubleQuoted << edge.parent << YAML::Comment(comment);
    }
    yaml << YAML::EndMap << YAML::EndMap;
  }
  yaml << YAML::EndMap << YAML::EndMap << YAML::EndMap;
  if (!yaml.good()) {
    throw std::runtime_error(yaml.GetLastError());
  }
  std::cout << yaml.c_str() << '\n';
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc == 2 && std::string_view(argv[1]) == "--help") {
    std::cout << usage;
    return 0;
  }
  if (argc < 2) {
    std::cerr << usage;
    return 1;
  }
  try {
    std::string prefix;
    std::string listener = "tf2_shm_listener";
    for (int i = 2; i < argc; i += 2) {
      const std::string_view option(argv[i]);
      if (i + 1 == argc || (option != "--frame-prefix" && option != "--listener-node")) {
        throw std::invalid_argument("Expected --frame-prefix PREFIX or --listener-node NAME");
      }
      (option == "--frame-prefix" ? prefix : listener) = argv[i + 1];
    }
    if (listener.empty()) {
      throw std::invalid_argument("Listener node name cannot be empty");
    }
    std::ifstream input(argv[1]);
    if (!input) {
      throw std::runtime_error("Cannot open URDF: " + std::string(argv[1]));
    }
    const std::string xml{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
    write_config(tf2_shm_robot_state_publisher::direct_writer_edges(xml, prefix), listener);
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
