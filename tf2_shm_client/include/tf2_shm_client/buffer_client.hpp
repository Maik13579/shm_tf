// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/async_buffer_interface.hpp>
#include <tf2_ros/buffer_interface.hpp>

#include <memory>
#include <string>
#include <utility>

namespace tf2_shm_client
{
struct ClientOptions
{
  /// Additional steady time for transport and executor scheduling.
  tf2::Duration response_margin{std::chrono::seconds(2)};
  rclcpp::CallbackGroup::SharedPtr callback_group;
};

/// The supplied node must outlive the client. Blocking calls require a spinning
/// executor able to process the client's responses on another thread.
class BufferClient final : public tf2_ros::BufferInterface, public tf2_ros::AsyncBufferInterface
{
  struct Interfaces
  {
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base;
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph;
    rclcpp::node_interfaces::NodeServicesInterface::SharedPtr services;
    rclcpp::node_interfaces::NodeTimersInterface::SharedPtr timers;
  };

public:
  template<class Node>
  explicit BufferClient(Node * node, std::string provider = "tf2_shm_lookup_provider",
    ClientOptions options = {})
  : BufferClient(Interfaces{node->get_node_base_interface(), node->get_node_graph_interface(),
        node->get_node_services_interface(), node->get_node_timers_interface()}, provider, options) {}

  template<class Node>
  explicit BufferClient(const std::shared_ptr<Node> & node,
    std::string provider = "tf2_shm_lookup_provider", ClientOptions options = {})
  : BufferClient(node.get(), provider, options) {}

  ~BufferClient() override;
  BufferClient(const BufferClient &) = delete;
  BufferClient & operator=(const BufferClient &) = delete;

  bool waitForServer(tf2::Duration timeout = std::chrono::seconds(2)) const;

  geometry_msgs::msg::TransformStamped lookupTransform(const std::string & target,
    const std::string & source, const tf2::TimePoint & time = tf2::TimePointZero,
    tf2::Duration timeout = {}) const override;
  geometry_msgs::msg::TransformStamped lookupTransform(const std::string & target,
    const tf2::TimePoint & target_time, const std::string & source,
    const tf2::TimePoint & source_time, const std::string & fixed,
    tf2::Duration timeout = {}) const override;

  bool canTransform(const std::string & target, const std::string & source,
    const tf2::TimePoint & time = tf2::TimePointZero, tf2::Duration timeout = {},
    std::string * error = nullptr) const override;
  bool canTransform(const std::string & target, const tf2::TimePoint & target_time,
    const std::string & source, const tf2::TimePoint & source_time,
    const std::string & fixed, tf2::Duration timeout = {},
    std::string * error = nullptr) const override;

  tf2_ros::TransformStampedFuture waitForTransform(const std::string & target,
    const std::string & source, const tf2::TimePoint & time, const tf2::Duration & timeout,
    tf2_ros::TransformReadyCallback callback = {}) override;
  tf2_ros::TransformStampedFuture waitForTransform(const std::string & target,
    const tf2::TimePoint & target_time, const std::string & source,
    const tf2::TimePoint & source_time, const std::string & fixed, const tf2::Duration & timeout,
    tf2_ros::TransformReadyCallback callback = {});

  geometry_msgs::msg::TransformStamped lookupTransform(const std::string & target,
    const std::string & source, const rclcpp::Time & time,
    const rclcpp::Duration & timeout = rclcpp::Duration::from_nanoseconds(0)) const
  {
    return lookupTransform(target, source, tf2_ros::fromRclcpp(time), tf2_ros::fromRclcpp(timeout));
  }

  geometry_msgs::msg::TransformStamped lookupTransform(const std::string & target,
    const rclcpp::Time & target_time, const std::string & source,
    const rclcpp::Time & source_time, const std::string & fixed,
    const rclcpp::Duration & timeout = rclcpp::Duration::from_nanoseconds(0)) const
  {
    return lookupTransform(target, tf2_ros::fromRclcpp(target_time), source,
      tf2_ros::fromRclcpp(source_time), fixed, tf2_ros::fromRclcpp(timeout));
  }

  bool canTransform(const std::string & target, const std::string & source,
    const rclcpp::Time & time, const rclcpp::Duration & timeout = rclcpp::Duration::from_nanoseconds(0),
    std::string * error = nullptr) const
  {
    return canTransform(target, source, tf2_ros::fromRclcpp(time), tf2_ros::fromRclcpp(timeout), error);
  }

  bool canTransform(const std::string & target, const rclcpp::Time & target_time,
    const std::string & source, const rclcpp::Time & source_time, const std::string & fixed,
    const rclcpp::Duration & timeout = rclcpp::Duration::from_nanoseconds(0),
    std::string * error = nullptr) const
  {
    return canTransform(target, tf2_ros::fromRclcpp(target_time), source,
      tf2_ros::fromRclcpp(source_time), fixed, tf2_ros::fromRclcpp(timeout), error);
  }

  tf2_ros::TransformStampedFuture waitForTransform(const std::string & target,
    const std::string & source, const rclcpp::Time & time, const rclcpp::Duration & timeout,
    tf2_ros::TransformReadyCallback callback = {})
  {
    return waitForTransform(target, source, tf2_ros::fromRclcpp(time),
      tf2_ros::fromRclcpp(timeout), std::move(callback));
  }

  tf2_ros::TransformStampedFuture waitForTransform(const std::string & target,
    const rclcpp::Time & target_time, const std::string & source,
    const rclcpp::Time & source_time, const std::string & fixed, const rclcpp::Duration & timeout,
    tf2_ros::TransformReadyCallback callback = {})
  {
    return waitForTransform(target, tf2_ros::fromRclcpp(target_time), source,
      tf2_ros::fromRclcpp(source_time), fixed, tf2_ros::fromRclcpp(timeout), std::move(callback));
  }

  /// Cancel local delivery. The provider retains its own bounded timeout.
  void cancel(const tf2_ros::TransformStampedFuture & future) override;

private:
  BufferClient(Interfaces interfaces, std::string provider, ClientOptions options);
  struct Impl;
  std::shared_ptr<Impl> impl_;
};
}  // namespace tf2_shm_client
