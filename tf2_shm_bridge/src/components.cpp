// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include "tf2_shm_bridge/writer.hpp"

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/qos_overriding_options.hpp"
#include "rclcpp_components/register_node_macro.hpp"

#include <memory>
#include <stdexcept>
#include <type_traits>

namespace tf2_shm_bridge
{
namespace
{
template<class Message>
constexpr bool stamped = !std::is_same_v<Message, geometry_msgs::msg::Pose> &&
  !std::is_same_v<Message, geometry_msgs::msg::PoseWithCovariance> &&
  !std::is_same_v<Message, geometry_msgs::msg::Transform>;

template<class Message>
WriterOptions parameters(rclcpp::Node & node)
{
  rcl_interfaces::msg::ParameterDescriptor startup;
  startup.read_only = true;
  WriterOptions options;
  options.domain_id = node.get_node_base_interface()->get_context()->get_domain_id();
  options.shm_prefix = node.declare_parameter("common.shm_prefix", options.shm_prefix, startup);
  options.shm_namespace =
    node.declare_parameter("common.shm_namespace", options.shm_namespace, startup);
  options.frame_id = node.declare_parameter<std::string>("frame_id", "", startup);
  options.child_frame_id = node.declare_parameter<std::string>("child_frame_id", "", startup);

  // Reject missing configuration before subscribing. Odometry and stamped
  // transforms can supply both frame names on each message.
  if (!stamped<Message> && options.frame_id.empty()) {
    throw std::invalid_argument("frame_id is required for unstamped messages");
  }
  if constexpr (!std::is_same_v<Message, nav_msgs::msg::Odometry> &&
    !std::is_same_v<Message, geometry_msgs::msg::TransformStamped>)
  {
    if (options.child_frame_id.empty()) {
      throw std::invalid_argument("child_frame_id is required for pose messages");
    }
  }
  return options;
}
}  // namespace

template<class Message>
class Bridge : public rclcpp::Node
{
protected:
  Bridge(const char * name, const rclcpp::NodeOptions & options)
  : Node(name, options), writer_(parameters<Message>(*this))
  {
    rclcpp::SubscriptionOptions subscription;
    subscription.qos_overriding_options = rclcpp::QosOverridingOptions::with_default_policies();
    input_ = this->create_subscription<Message>("input", rclcpp::SensorDataQoS(),
      [this](const Message & message) {
        const auto result = forward(message);
        if (!result) {
          RCLCPP_WARN_THROTTLE(get_logger(), warning_clock_, 5000,
            "Cannot write transform from %s: %s", input_->get_topic_name(), result.description());
        }
      }, subscription);
  }

private:
  WriteResult forward(const Message & message)
  {
    if constexpr (stamped<Message>) {
      return writer_.write(message);
    } else {
      // Only a headerless message needs the node clock, including simulated time.
      return writer_.write(message, now().nanoseconds());
    }
  }

  Writer writer_;
  rclcpp::Clock warning_clock_{RCL_STEADY_TIME};
  typename rclcpp::Subscription<Message>::SharedPtr input_;
};

class OdometryBridge final : public Bridge<nav_msgs::msg::Odometry>
{
public:
  explicit OdometryBridge(const rclcpp::NodeOptions & options)
  : Bridge("odometry_bridge", options) {}
};

class PoseStampedBridge final : public Bridge<geometry_msgs::msg::PoseStamped>
{
public:
  explicit PoseStampedBridge(const rclcpp::NodeOptions & options)
  : Bridge("pose_stamped_bridge", options) {}
};

class PoseWithCovarianceStampedBridge final : public Bridge<geometry_msgs::msg::PoseWithCovarianceStamped>
{
public:
  explicit PoseWithCovarianceStampedBridge(const rclcpp::NodeOptions & options)
  : Bridge("pose_with_covariance_stamped_bridge", options) {}
};

class TransformStampedBridge final : public Bridge<geometry_msgs::msg::TransformStamped>
{
public:
  explicit TransformStampedBridge(const rclcpp::NodeOptions & options)
  : Bridge("transform_stamped_bridge", options) {}
};

class PoseBridge final : public Bridge<geometry_msgs::msg::Pose>
{
public:
  explicit PoseBridge(const rclcpp::NodeOptions & options)
  : Bridge("pose_bridge", options) {}
};

class PoseWithCovarianceBridge final : public Bridge<geometry_msgs::msg::PoseWithCovariance>
{
public:
  explicit PoseWithCovarianceBridge(const rclcpp::NodeOptions & options)
  : Bridge("pose_with_covariance_bridge", options) {}
};

class TransformBridge final : public Bridge<geometry_msgs::msg::Transform>
{
public:
  explicit TransformBridge(const rclcpp::NodeOptions & options)
  : Bridge("transform_bridge", options) {}
};
}  // namespace tf2_shm_bridge

RCLCPP_COMPONENTS_REGISTER_NODE(tf2_shm_bridge::OdometryBridge);
RCLCPP_COMPONENTS_REGISTER_NODE(tf2_shm_bridge::PoseStampedBridge);
RCLCPP_COMPONENTS_REGISTER_NODE(tf2_shm_bridge::PoseWithCovarianceStampedBridge);
RCLCPP_COMPONENTS_REGISTER_NODE(tf2_shm_bridge::TransformStampedBridge);
RCLCPP_COMPONENTS_REGISTER_NODE(tf2_shm_bridge::PoseBridge);
RCLCPP_COMPONENTS_REGISTER_NODE(tf2_shm_bridge::PoseWithCovarianceBridge);
RCLCPP_COMPONENTS_REGISTER_NODE(tf2_shm_bridge::TransformBridge);
