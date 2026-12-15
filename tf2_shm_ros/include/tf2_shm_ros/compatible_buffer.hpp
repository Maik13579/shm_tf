// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <tf2_ros/buffer.hpp>

#include <utility>

#include "tf2_shm_ros/buffer.hpp"

namespace tf2_shm_ros
{
/// Read-only bridge for consumers that require a concrete tf2_ros::Buffer.
/// Only the virtual TF2 operations below use the shared history. Never attach
/// a TransformListener to this buffer. Run the shared listener separately.
class CompatibleBuffer final : public tf2_ros::Buffer
{
public:
  using SharedPtr = std::shared_ptr<CompatibleBuffer>;
  using tf2_ros::Buffer::canTransform;
  using tf2_ros::Buffer::lookupTransform;
  using tf2_ros::Buffer::waitForTransform;

  /// Use the default context. Set a timer before passing the buffer to TF2
  /// if deferred callbacks must run on an executor.
  explicit CompatibleBuffer(rclcpp::Clock::SharedPtr clock, BufferOptions options = {});

  /// Accept regular and lifecycle nodes without retaining the owning node.
  template<class NodeT, class = decltype(std::declval<NodeT &>().get_node_base_interface())>
  explicit CompatibleBuffer(NodeT & node, BufferOptions options = {},
    rclcpp::CallbackGroup::SharedPtr group = {})
  : tf2_ros::Buffer(node.get_clock()),
    reader_(node.get_node_base_interface(), node.get_node_timers_interface(),
      std::move(options), std::move(group))
  {
    setUsingDedicatedThread(true);
  }

  /// TF2's setter is non-virtual. Call this on the adapter before upcasting.
  void setCreateTimerInterface(tf2_ros::CreateTimerInterface::SharedPtr timer);

  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const std::string & source,
    const tf2::TimePoint & time) const override;
  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const std::string & source,
    const tf2::TimePoint & time, tf2::Duration timeout) const override;
  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const tf2::TimePoint & target_time,
    const std::string & source, const tf2::TimePoint & source_time,
    const std::string & fixed) const override;
  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const tf2::TimePoint & target_time,
    const std::string & source, const tf2::TimePoint & source_time,
    const std::string & fixed, tf2::Duration timeout) const override;

  bool canTransform(const std::string & target, const std::string & source,
    const tf2::TimePoint & time, std::string * error = nullptr) const override;
  bool canTransform(const std::string & target, const std::string & source,
    const tf2::TimePoint & time, tf2::Duration timeout, std::string * error = nullptr) const override;
  bool canTransform(const std::string & target, const tf2::TimePoint & target_time,
    const std::string & source, const tf2::TimePoint & source_time,
    const std::string & fixed, std::string * error = nullptr) const override;
  bool canTransform(const std::string & target, const tf2::TimePoint & target_time,
    const std::string & source, const tf2::TimePoint & source_time,
    const std::string & fixed, tf2::Duration timeout, std::string * error = nullptr) const override;

  tf2_ros::TransformStampedFuture waitForTransform(const std::string & target,
    const std::string & source, const tf2::TimePoint & time, const tf2::Duration & timeout,
    tf2_ros::TransformReadyCallback callback) override;
  void cancel(const tf2_ros::TransformStampedFuture & future) override;
  void clear() override;
  std::vector<std::string> getAllFrameNames() const override;

private:
  // Writes through a stock base pointer can only populate its private history.
  using tf2::BufferCore::setTransform;
  tf2_shm_ros::Buffer reader_;
};
}  // namespace tf2_shm_ros
