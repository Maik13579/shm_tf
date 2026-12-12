// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Supply deterministic transform samples for the Python integration test.

#include <chrono>
#include <iostream>

#include "tf2_shm_core/graph.hpp"

int main(int argc, char ** argv)
{
  if (argc != 2) {return 2;}
  tf2_shm::WriterOptions options;
  options.shm_namespace = argv[1];
  options.max_frames = 16;
  tf2_shm::GraphWriter writer(options);
  const auto insert = [&](const std::string & parent, const std::string & child,
      tf2_shm::Timestamp stamp, double x, bool fixed = false) {
      return writer.insert(parent, child, stamp,
        {Eigen::Quaterniond::Identity(), Eigen::Vector3d(x, 0, 0)}, fixed).status;
    };
  insert("fixed", "mount", 1, 4, true);
  insert("mount", "robot/source", 10, 10);
  insert("mount", "robot/source", 30, 30);
  insert("fixed", "target", 10, 20);
  insert("fixed", "target", 30, 60);
  std::cout << "ready" << std::endl;
  std::string command;
  while (std::getline(std::cin, command)) {
    if (command == "advance") {insert("mount", "robot/source", 40, 40);}
    if (command == "add_frame") {insert("mount", "robot/camera", 35, 3);}
    if (command == "stop") {break;}
  }
}
