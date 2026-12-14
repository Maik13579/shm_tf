// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_shm_core/direct_ring_writer.hpp"

#include <atomic>
#include <memory>
#include <string>

namespace tf2_shm_controllers
{
/// One active controller owns one writer. Only the update thread calls insert().
class OdometryWriter
{
public:
  static std::shared_ptr<OdometryWriter> create(
    rclcpp_lifecycle::LifecycleNode & node, const nav_msgs::msg::Odometry & msg);

  void insert(const nav_msgs::msg::Odometry & msg);
  void insert(const rclcpp::Time & time, double x, double y, double yaw);

private:
  OdometryWriter(rclcpp_lifecycle::LifecycleNode & node, const nav_msgs::msg::Odometry & msg);
  void connect();
  void append(tf2_shm::Timestamp stamp, const tf2_shm::Pose & pose);

  const rclcpp::Logger logger_;
  const std::string parent_;
  const std::string child_;
  tf2_shm::NamespaceOptions options_;
  std::unique_ptr<tf2_shm::DirectRingWriter> ring_;
  // true grants the control loop exclusive use, false hands ownership to the retry timer.
  std::atomic<bool> connected_{false};
  bool warned_{false};
  rclcpp::TimerBase::SharedPtr retry_;
};
}  // namespace tf2_shm_controllers
