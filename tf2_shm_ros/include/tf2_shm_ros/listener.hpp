// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Declare the shared memory writer node for the ROS listener.

#pragma once

#include <rclcpp/rclcpp.hpp>

namespace tf2_shm_ros
{
/// Owns the sole writer for a graph. Usable standalone or as an rclcpp component.
class Listener : public rclcpp::Node
{
public:
  explicit Listener(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~Listener() override;

private:
  struct State;
  std::shared_ptr<State> state_;
  rclcpp::JumpHandler::SharedPtr clock_jump_;
};
}  // namespace tf2_shm_ros
