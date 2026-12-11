// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Provide the standalone entry point for the ROS listener.

#include "tf2_shm_ros/listener.hpp"

int main(int argc, char ** argv)
{
  try {
    rclcpp::init(argc, argv);
    auto listener = std::make_shared<tf2_shm_ros::Listener>();
    rclcpp::spin(listener);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("tf2_shm_listener"), "%s", error.what());
    if (rclcpp::ok()) {rclcpp::shutdown();}
    return 1;
  }
  if (rclcpp::ok()) {rclcpp::shutdown();}
  return 0;
}
