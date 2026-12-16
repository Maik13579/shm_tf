// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "shm_tf_core/direct_ring_writer.hpp"

#include <atomic>
#include <memory>
#include <string>

namespace shm_tf_controllers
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
  void append(shm_tf::Timestamp stamp, const shm_tf::Pose & pose);

  const rclcpp::Logger logger_;
  const std::string parent_;
  const std::string child_;
  shm_tf::NamespaceOptions options_;
  std::unique_ptr<shm_tf::DirectRingWriter> ring_;
  // true grants the control loop exclusive use, false hands ownership to the retry timer.
  std::atomic<bool> connected_{false};
  bool warned_{false};
  rclcpp::TimerBase::SharedPtr retry_;
};
}  // namespace shm_tf_controllers
