// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Interpose individual TF2 BufferCore reads for opt-in Linux clients.

#include <cstdlib>

#include <tf2/buffer_core.hpp>
#include <tf2_ros/buffer.hpp>

#include "preload_internal.hpp"
#include <rclcpp/contexts/default_context.hpp>

namespace tf2_shm_preload
{
const tf2_shm_ros::BufferOptions & options()
{
  static const auto config = [] {
      tf2_shm_ros::BufferOptions options;
      const auto context = rclcpp::contexts::get_global_default_context();
      if (context->is_valid()) {options.domain_id = context->get_domain_id();}
      if (const auto * name = std::getenv("TF2_SHM_NAMESPACE")) {
        options.shm_namespace = name;
      }
      if (const auto * prefix = std::getenv("TF2_SHM_PREFIX")) {
        options.shm_prefix = prefix;
      }
      return options;
    }();
  return config;
}

tf2_shm_ros::Buffer & reader()
{
  // Neither dlopen nor creating an ordinary ROS subscription opens a buffer.
  // All redirected methods first touch shared memory on an actual lookup.
  static tf2_shm_ros::Buffer buffer(options());
  return buffer;
}
}  // namespace tf2_shm_preload

using tf2_shm_preload::reader;

// The executable still allocates its stock TF2 objects. Defining the exact
// same exported member signatures lets the loader redirect their calls while
// preserving object layout and vtable offsets.
geometry_msgs::msg::TransformStamped tf2::BufferCore::lookupTransform(
  const std::string & target, const std::string & source, const tf2::TimePoint & time) const
{
  return reader().lookupTransform(target, source, time);
}

bool tf2::BufferCore::canTransform(
  const std::string & target, const std::string & source, const tf2::TimePoint & time,
  std::string * error) const
{
  return reader().canTransform(target, source, time, error);
}

geometry_msgs::msg::TransformStamped tf2::BufferCore::lookupTransform(
  const std::string & target, const tf2::TimePoint & target_time,
  const std::string & source, const tf2::TimePoint & source_time, const std::string & fixed) const
{
  return reader().lookupTransform(target, target_time, source, source_time, fixed);
}

bool tf2::BufferCore::canTransform(
  const std::string & target, const tf2::TimePoint & target_time,
  const std::string & source, const tf2::TimePoint & source_time, const std::string & fixed,
  std::string * error) const
{
  return reader().canTransform(target, target_time, source, source_time, fixed, error);
}

geometry_msgs::msg::TransformStamped tf2_ros::Buffer::lookupTransform(
  const std::string & target, const std::string & source, const tf2::TimePoint & time,
  const tf2::Duration timeout) const
{
  return reader().lookupTransform(target, source, time, timeout);
}

bool tf2_ros::Buffer::canTransform(
  const std::string & target, const std::string & source, const tf2::TimePoint & time,
  const tf2::Duration timeout, std::string * error) const
{
  return reader().canTransform(target, source, time, timeout, error);
}

geometry_msgs::msg::TransformStamped tf2_ros::Buffer::lookupTransform(
  const std::string & target, const tf2::TimePoint & target_time,
  const std::string & source, const tf2::TimePoint & source_time, const std::string & fixed,
  const tf2::Duration timeout) const
{
  return reader().lookupTransform(target, target_time, source, source_time, fixed, timeout);
}

bool tf2_ros::Buffer::canTransform(
  const std::string & target, const tf2::TimePoint & target_time,
  const std::string & source, const tf2::TimePoint & source_time, const std::string & fixed,
  const tf2::Duration timeout, std::string * error) const
{
  return reader().canTransform(target, target_time, source, source_time, fixed, timeout, error);
}

std::vector<std::string> tf2::BufferCore::getAllFrameNames() const
{
  return reader().getAllFrameNames();
}

std::string tf2::BufferCore::allFramesAsYAML(tf2::TimePoint time) const
{
  return reader().allFramesAsYAML(time);
}

std::string tf2::BufferCore::allFramesAsYAML() const
{
  return reader().allFramesAsYAML();
}

std::string tf2::BufferCore::allFramesAsString() const
{
  return reader().allFramesAsString();
}

bool tf2::BufferCore::_frameExists(const std::string & frame) const
{
  return reader()._frameExists(frame);
}

bool tf2::BufferCore::_getParent(const std::string & frame, tf2::TimePoint time,
  std::string & parent) const
{
  return reader()._getParent(frame, time, parent);
}

void tf2::BufferCore::_getFrameStrings(std::vector<std::string> & frames) const
{
  reader()._getFrameStrings(frames);
}

bool tf2::BufferCore::setTransform(const geometry_msgs::msg::TransformStamped &,
  const std::string &, bool)
{
  throw tf2::InvalidArgumentException("TF2 preload is read-only. Publish TF through the listener.");
}

void tf2::BufferCore::clear()
{
  // TF2 calls clear on local clock jumps. The writer owns shared resets;
  // one client must never clear history for other processes.
}
