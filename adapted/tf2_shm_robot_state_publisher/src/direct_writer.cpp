// SPDX-License-Identifier: Apache-2.0

#include "robot_state_publisher.hpp"

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/logging.hpp>

#include <exception>

namespace tf2_shm_robot_state_publisher
{
tf2_shm::NamespaceOptions RobotStatePublisher::writerOptions(rclcpp::Node & node)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  tf2_shm::NamespaceOptions options;
  options.domain_id = node.get_node_base_interface()->get_context()->get_domain_id();
  descriptor.description = "POSIX shared-memory name prefix";
  options.shm_prefix = node.declare_parameter<std::string>("common.shm_prefix", "tf2_shm", descriptor);
  descriptor.description = "Shared-memory namespace within the ROS domain";
  options.shm_namespace =
    node.declare_parameter<std::string>("common.shm_namespace", "default", descriptor);
  return options;
}

void RobotStatePublisher::writeDirectTransform(
  const geometry_msgs::msg::TransformStamped & transform)
{
  const auto & parent = transform.header.frame_id;
  const auto & child = transform.child_frame_id;
  const auto & stamp = transform.header.stamp;
  const auto & position = transform.transform.translation;
  const auto & rotation = transform.transform.rotation;
  try {
    using tf2_shm::InsertStatus;
    const auto result = writers_.insert(parent, child,
        static_cast<tf2_shm::Timestamp>(stamp.sec) * 1000000000 + stamp.nanosec,
        {{rotation.w, rotation.x, rotation.y, rotation.z}, {position.x, position.y, position.z}});
    if (!result) {
      RCLCPP_WARN_THROTTLE(get_logger(), warning_clock_, 1000,
        "No direct ring for %s -> %s. Check the listener and buffer.direct_writers.",
        parent.c_str(), child.c_str());
    } else if (*result != InsertStatus::accepted && *result != InsertStatus::duplicate &&
      *result != InsertStatus::older)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), warning_clock_, 1000,
        "Direct write for %s -> %s failed (status %d)", parent.c_str(), child.c_str(),
        static_cast<int>(*result));
    }
  } catch (const std::exception & error) {
    RCLCPP_WARN_THROTTLE(get_logger(), warning_clock_, 1000,
      "Direct write for %s -> %s failed: %s", parent.c_str(), child.c_str(), error.what());
  }
}
}  // namespace tf2_shm_robot_state_publisher
