// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include "odometry_writer.hpp"

#include <chrono>
#include <cmath>
#include <exception>

namespace tf2_shm_controllers
{
namespace
{
std::string parameter(rclcpp_lifecycle::LifecycleNode & node,
  const std::string & name, const std::string & fallback)
{
  if (!node.has_parameter(name)) {
    return node.declare_parameter<std::string>(name, fallback);
  }
  return node.get_parameter(name).as_string();
}
}  // namespace

OdometryWriter::OdometryWriter(rclcpp_lifecycle::LifecycleNode & node,
  const nav_msgs::msg::Odometry & msg)
: logger_(node.get_logger()), parent_(msg.header.frame_id), child_(msg.child_frame_id)
{
  options_.domain_id = node.get_node_base_interface()->get_context()->get_domain_id();
  options_.shm_namespace = parameter(node, "common.shm_namespace", options_.shm_namespace);
  options_.shm_prefix = parameter(node, "common.shm_prefix", options_.shm_prefix);
}

std::shared_ptr<OdometryWriter> OdometryWriter::create(
  rclcpp_lifecycle::LifecycleNode & node, const nav_msgs::msg::Odometry & msg)
{
  try {
    auto writer = std::shared_ptr<OdometryWriter>(new OdometryWriter(node, msg));
    writer->connect();
    // A queued callback may outlive deactivation. It must never access the
    // controller or keep a retired writer alive through a reference cycle.
    writer->retry_ = node.create_wall_timer(std::chrono::milliseconds(250),
      [weak = std::weak_ptr<OdometryWriter>(writer)] {
        if (auto active = weak.lock()) {active->connect();}
      });
    return writer;
  } catch (const std::exception & error) {
    RCLCPP_WARN(node.get_logger(), "Shared-memory odometry disabled: %s", error.what());
    return {};
  }
}

void OdometryWriter::connect()
{
  // The default mutually exclusive callback group serializes timer callbacks.
  // Never unmap the ring until the update thread has handed it back.
  if (connected_.load(std::memory_order_acquire)) {return;}
  ring_.reset();
  try {
    ring_ = std::make_unique<tf2_shm::DirectRingWriter>(options_, parent_, child_);
    connected_.store(true, std::memory_order_release);
    warned_ = false;
  } catch (const std::exception & error) {
    if (!warned_) {
      RCLCPP_WARN(logger_, "Cannot claim %s -> %s (%s). Retrying in the background.",
        parent_.c_str(), child_.c_str(), error.what());
      warned_ = true;
    }
  }
}

void OdometryWriter::insert(const nav_msgs::msg::Odometry & msg)
{
  const auto & p = msg.pose.pose.position;
  const auto & q = msg.pose.pose.orientation;
  const auto & stamp = msg.header.stamp;
  append(
    static_cast<tf2_shm::Timestamp>(stamp.sec) * 1000000000 + stamp.nanosec,
    {{q.w, q.x, q.y, q.z}, {p.x, p.y, p.z}});
}

void OdometryWriter::insert(const rclcpp::Time & time, double x, double y, double yaw)
{
  const auto half = yaw * 0.5;
  append(time.nanoseconds(), {{std::cos(half), 0.0, 0.0, std::sin(half)}, {x, y, 0.0}});
}

void OdometryWriter::append(tf2_shm::Timestamp stamp, const tf2_shm::Pose & pose)
{
  // Mapping, logging and retries stay outside the regular control update.
  if (!connected_.load(std::memory_order_acquire)) {return;}
  const auto status = ring_->insert(stamp, pose);
  if (status == tf2_shm::InsertStatus::listener_unavailable ||
    status == tf2_shm::InsertStatus::stale_handle)
  {
    connected_.store(false, std::memory_order_release);
  }
}
}  // namespace tf2_shm_controllers
