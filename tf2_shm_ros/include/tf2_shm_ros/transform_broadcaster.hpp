// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/create_publisher.hpp"
#include "rclcpp/node_interfaces/get_node_parameters_interface.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_ros/qos.hpp"
#include "tf2_shm_core/registry.hpp"

#if __has_include("rclcpp/node_interfaces/node_interfaces.hpp")
#include "rclcpp/node_interfaces/node_interfaces.hpp"
#endif

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace tf2_shm_ros
{
enum class BroadcastMode {shm_only, shm_then_tf, tf_then_shm};

struct BroadcasterOptions : tf2_shm::NamespaceOptions
{
  BroadcastMode mode{BroadcastMode::shm_then_tf};
};

struct BroadcastResult
{
  /// Empty if the update had no direct ring or storing it threw.
  std::optional<tf2_shm::InsertStatus> status;
  /// Direct-write failure message, if any. An ordinary ROS-only edge is valid in hybrid mode.
  std::string error;
};

/// Broadcast dynamic TF using direct rings and an optional standard ROS publisher.
class TransformBroadcaster
{
public:
  using NodeParametersInterface = rclcpp::node_interfaces::NodeParametersInterface;
  using NodeTopicsInterface = rclcpp::node_interfaces::NodeTopicsInterface;
#if __has_include("rclcpp/node_interfaces/node_interfaces.hpp")
  using RequiredInterfaces = rclcpp::node_interfaces::NodeInterfaces<
    NodeParametersInterface, NodeTopicsInterface>;
#endif

  template<class NodeT, class AllocatorT = std::allocator<void>>
  TransformBroadcaster(
    NodeT && node,
    const rclcpp::QoS & qos = tf2_ros::DynamicBroadcasterQoS(),
    const rclcpp::PublisherOptionsWithAllocator<AllocatorT> & publisher_options =
    default_publisher_options<AllocatorT>(),
    BroadcasterOptions options = {})
  : TransformBroadcaster(
      rclcpp::node_interfaces::get_node_parameters_interface(node),
      rclcpp::node_interfaces::get_node_topics_interface(node),
      qos, publisher_options, std::move(options)) {}

  template<class NodeT>
  TransformBroadcaster(NodeT && node, BroadcasterOptions options)
  : TransformBroadcaster(std::forward<NodeT>(node), tf2_ros::DynamicBroadcasterQoS(),
      default_publisher_options<std::allocator<void>>(), std::move(options)) {}

  template<class AllocatorT = std::allocator<void>>
  TransformBroadcaster(
    NodeParametersInterface::SharedPtr node_parameters,
    NodeTopicsInterface::SharedPtr node_topics,
    const rclcpp::QoS & qos = tf2_ros::DynamicBroadcasterQoS(),
    const rclcpp::PublisherOptionsWithAllocator<AllocatorT> & publisher_options =
    default_publisher_options<AllocatorT>(),
    BroadcasterOptions options = {})
  : TransformBroadcaster(ImplTag{}, node_topics, options)
  {
    if (options.mode != BroadcastMode::shm_only) {
      auto publisher = rclcpp::create_publisher<tf2_msgs::msg::TFMessage>(
        node_parameters, node_topics, "/tf", qos, publisher_options);
      publish_ = [publisher = std::move(publisher)](const Transform * transforms, std::size_t count) {
          tf2_msgs::msg::TFMessage message;
          if (count) {message.transforms.assign(transforms, transforms + count);}
          publisher->publish(message);
        };
    }
  }

  ~TransformBroadcaster();

  void sendTransform(const geometry_msgs::msg::TransformStamped & transform);
  void sendTransform(const std::vector<geometry_msgs::msg::TransformStamped> & transforms);
  /// Send one batch and report the direct-write outcome for each input in order.
  /// If enabled, ROS publication sends the original batch and may throw on failure.
  std::vector<BroadcastResult> sendTransformBatch(
    const std::vector<geometry_msgs::msg::TransformStamped> & transforms);

private:
  using Transform = geometry_msgs::msg::TransformStamped;
  struct ImplTag {};

  template<class AllocatorT>
  static auto default_publisher_options()
  {
    rclcpp::PublisherOptionsWithAllocator<AllocatorT> options;
    options.qos_overriding_options = rclcpp::QosOverridingOptions{
      rclcpp::QosPolicyKind::Depth, rclcpp::QosPolicyKind::Durability,
      rclcpp::QosPolicyKind::History, rclcpp::QosPolicyKind::Reliability};
    return options;
  }

  TransformBroadcaster(ImplTag, const NodeTopicsInterface::SharedPtr & node_topics,
    const BroadcasterOptions & options);
  void send(const Transform * transforms, std::size_t count, BroadcastResult * output = nullptr);

  struct Impl;
  std::unique_ptr<Impl> impl_;
  std::function<void(const Transform *, std::size_t)> publish_;
};
}  // namespace tf2_shm_ros
