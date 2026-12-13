// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Bind RViz transformer calls to the native-backed ROS buffer.

#include "shared_memory_transformer.hpp"

#include <stdexcept>
#include <utility>

#include <pluginlib/class_list_macros.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace tf2_shm_rviz
{
namespace
{
std::string read_setting(rclcpp::Node & node, const std::string & name,
  const std::string & default_value, const std::string & description)
{
  // RViz can recreate the plugin on the same node when the user switches transformers.
  if (node.has_parameter(name)) {
    return node.get_parameter(name).as_string();
  }
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  descriptor.description = description;
  return node.declare_parameter(name, default_value, descriptor);
}

template<typename Operation>
auto transform_for_rviz(Operation operation)
{
  try {
    return operation();
  } catch (const tf2::TransformException & error) {
    // FrameManager catches this type when the transform cannot be rendered yet.
    throw rviz_common::transformation::FrameTransformerException(error.what());
  }
}
}  // namespace

void SharedMemoryTransformer::initialize(
  rviz_common::ros_integration::RosNodeAbstractionIface::WeakPtr rviz_node,
  rclcpp::Clock::SharedPtr)
{
  const auto abstraction = rviz_node.lock();
  const auto node = abstraction ? abstraction->get_raw_node() : nullptr;
  if (!node) {
    throw std::invalid_argument("Shared Memory TF requires RViz's ROS node");
  }
  tf2_shm_ros::BufferOptions options;
  options.shm_namespace = read_setting(*node, "tf2_shm.shm_namespace", options.shm_namespace,
      "Shared memory namespace of the TF listener");
  options.shm_prefix = read_setting(*node, "tf2_shm.shm_prefix", options.shm_prefix,
      "Shared memory prefix of the TF listener");
  // Use RViz's node for domain selection, shutdown, and deferred callback delivery.
  buffer_ = std::make_unique<tf2_shm_ros::Buffer>(*node, std::move(options));
}

void SharedMemoryTransformer::clear()
{
  buffer_->clear();
}

bool SharedMemoryTransformer::getParent(const std::string & frame, std::string & parent) const
{
  return buffer_->_getParent(frame, tf2::TimePointZero, parent);
}

std::vector<std::string> SharedMemoryTransformer::getAllFrameNames() const
{
  return buffer_->getAllFrameNames();
}

bool SharedMemoryTransformer::frameHasProblems(const std::string & frame, std::string & error) const
{
  if (buffer_->_frameExists(frame)) {
    error.clear();
    return false;
  }
  error = "Frame [" + frame + "] is unavailable in shared memory";
  return true;
}

rviz_common::transformation::TransformationLibraryConnector::WeakPtr
SharedMemoryTransformer::getConnector()
{
  return {};
}

geometry_msgs::msg::PoseStamped SharedMemoryTransformer::transform(
  const geometry_msgs::msg::PoseStamped & pose, const std::string & target)
{
  return transform_for_rviz([&] {return buffer_->transform(pose, target);});
}

geometry_msgs::msg::TransformStamped SharedMemoryTransformer::lookupTransform(
  const std::string & target, const std::string & source, const tf2::TimePoint & time) const
{
  return transform_for_rviz([&] {return buffer_->lookupTransform(target, source, time);});
}

geometry_msgs::msg::TransformStamped SharedMemoryTransformer::lookupTransform(
  const std::string & target, const tf2::TimePoint & target_time,
  const std::string & source, const tf2::TimePoint & source_time, const std::string & fixed) const
{
  return transform_for_rviz([&] {
      return buffer_->lookupTransform(target, target_time, source, source_time, fixed);
    });
}

bool SharedMemoryTransformer::canTransform(
  const std::string & target, const std::string & source,
  const tf2::TimePoint & time, std::string * error) const
{
  return buffer_->canTransform(target, source, time, error);
}

bool SharedMemoryTransformer::canTransform(
  const std::string & target, const tf2::TimePoint & target_time,
  const std::string & source, const tf2::TimePoint & source_time,
  const std::string & fixed, std::string * error) const
{
  return buffer_->canTransform(target, target_time, source, source_time, fixed, error);
}

tf2_ros::TransformStampedFuture SharedMemoryTransformer::waitForTransform(
  const std::string & target, const std::string & source,
  const tf2::TimePoint & time, const tf2::Duration & timeout,
  tf2_ros::TransformReadyCallback callback)
{
  return buffer_->waitForTransform(target, source, time, timeout, std::move(callback));
}

void SharedMemoryTransformer::cancel(const tf2_ros::TransformStampedFuture & future)
{
  buffer_->cancel(future);
}

}  // namespace tf2_shm_rviz

PLUGINLIB_EXPORT_CLASS(tf2_shm_rviz::SharedMemoryTransformer,
  rviz_common::transformation::FrameTransformer)
