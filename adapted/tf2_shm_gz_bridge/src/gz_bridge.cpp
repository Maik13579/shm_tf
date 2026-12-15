// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include "gz_bridge.hpp"

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "ros_gz_bridge/convert/tf2_msgs.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_shm_ros/transform_broadcaster.hpp"

#include <algorithm>
#include <exception>
#include <functional>
#include <stdexcept>
#include <string>

namespace tf2_shm_gz_bridge
{
// Gazebo dispatches on transport threads. Keep callback state independent
// of the component so an in-flight batch can finish safely during unload.
struct GzBridge::Output
{
  Output(rclcpp::Node & node, const tf2_shm_ros::BroadcasterOptions & options)
  : broadcaster(node, options), logger(node.get_logger()) {}

  void forward(const gz::msgs::Pose_V & poses)
  {
    try {
      // The upstream converter handles scoped frame names and per-pose stamps.
      tf2_msgs::msg::TFMessage message;
      ros_gz_bridge::convert_gz_to_ros(poses, message);
      auto & transforms = message.transforms;
      const auto missing = std::remove_if(transforms.begin(), transforms.end(),
        [](const auto & tf) {
          return tf.header.frame_id.empty() || tf.child_frame_id.empty() ||
                 tf.header.frame_id == tf.child_frame_id;
        });
      if (missing != transforms.end()) {
        RCLCPP_WARN_THROTTLE(logger, warning_clock, 5000,
          "Skipping Gazebo poses without distinct parent and child TF frame IDs");
        transforms.erase(missing, transforms.end());
      }

      // The broadcaster tries every ring before sending the optional ROS batch.
      if (!transforms.empty()) {broadcaster.sendTransform(transforms);}
    } catch (const std::exception & error) {
      // In shm_only mode the broadcaster reports a missing ring after trying
      // the rest of the batch. Never propagate that error into Gazebo Transport.
      RCLCPP_WARN_THROTTLE(logger, warning_clock, 5000,
        "Gazebo TF bridge could not forward all transforms: %s", error.what());
    }
  }

  tf2_shm_ros::TransformBroadcaster broadcaster;
  rclcpp::Logger logger;
  rclcpp::Clock warning_clock{RCL_STEADY_TIME};
};

GzBridge::GzBridge(const rclcpp::NodeOptions & options)
: Node("tf2_shm_gz_bridge", options)
{
  rcl_interfaces::msg::ParameterDescriptor startup;
  startup.read_only = true;
  const auto topic = declare_parameter<std::string>("gz.topic", "/tf", startup);
  tf2_shm_ros::BroadcasterOptions output;
  output.shm_prefix = declare_parameter("common.shm_prefix", output.shm_prefix, startup);
  output.shm_namespace = declare_parameter("common.shm_namespace", output.shm_namespace, startup);
  const bool mirror = declare_parameter("ros.publish_dynamic", true, startup);
  output.mode = mirror ? tf2_shm_ros::BroadcastMode::shm_then_tf :
    tf2_shm_ros::BroadcastMode::shm_only;
  output_ = std::make_shared<Output>(*this, output);

  // Let Gazebo deduce the message type from the callback. Newer Transport
  // releases forward all Subscribe arguments through a variadic template.
  const std::function<void(const gz::msgs::Pose_V &)> receive =
    [weak = std::weak_ptr<Output>(output_)](const gz::msgs::Pose_V & poses) {
      if (auto target = weak.lock()) {target->forward(poses);}
    };
  if (topic.empty() || !transport_.Subscribe(topic, receive)) {
    throw std::invalid_argument("Cannot subscribe to Gazebo TF topic '" + topic + "'");
  }
}

}  // namespace tf2_shm_gz_bridge

RCLCPP_COMPONENTS_REGISTER_NODE(tf2_shm_gz_bridge::GzBridge)
