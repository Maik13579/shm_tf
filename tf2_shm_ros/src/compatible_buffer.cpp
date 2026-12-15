// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "tf2_shm_ros/compatible_buffer.hpp"

namespace tf2_shm_ros
{
using Transform = geometry_msgs::msg::TransformStamped;

CompatibleBuffer::CompatibleBuffer(rclcpp::Clock::SharedPtr clock, BufferOptions options)
: tf2_ros::Buffer(std::move(clock)), reader_(std::move(options))
{
  // Timed waits can progress independently of this node's executor. The
  // shared listener services the rings, so no local listener thread is needed.
  setUsingDedicatedThread(true);
}

void CompatibleBuffer::setCreateTimerInterface(tf2_ros::CreateTimerInterface::SharedPtr timer)
{
  reader_.setCreateTimerInterface(std::move(timer));
}

Transform CompatibleBuffer::lookupTransform(const std::string & target, const std::string & source,
  const tf2::TimePoint & time) const
{
  return reader_.lookupTransform(target, source, time);
}

Transform CompatibleBuffer::lookupTransform(const std::string & target, const std::string & source,
  const tf2::TimePoint & time, tf2::Duration timeout) const
{
  return reader_.lookupTransform(target, source, time, timeout);
}

Transform CompatibleBuffer::lookupTransform(
  const std::string & target, const tf2::TimePoint & target_time,
  const std::string & source, const tf2::TimePoint & source_time, const std::string & fixed) const
{
  return reader_.lookupTransform(target, target_time, source, source_time, fixed);
}

Transform CompatibleBuffer::lookupTransform(
  const std::string & target, const tf2::TimePoint & target_time,
  const std::string & source, const tf2::TimePoint & source_time,
  const std::string & fixed, tf2::Duration timeout) const
{
  return reader_.lookupTransform(target, target_time, source, source_time, fixed, timeout);
}

bool CompatibleBuffer::canTransform(const std::string & target, const std::string & source,
  const tf2::TimePoint & time, std::string * error) const
{
  return reader_.canTransform(target, source, time, error);
}

bool CompatibleBuffer::canTransform(const std::string & target, const std::string & source,
  const tf2::TimePoint & time, tf2::Duration timeout, std::string * error) const
{
  return reader_.canTransform(target, source, time, timeout, error);
}

bool CompatibleBuffer::canTransform(const std::string & target, const tf2::TimePoint & target_time,
  const std::string & source, const tf2::TimePoint & source_time,
  const std::string & fixed, std::string * error) const
{
  return reader_.canTransform(target, target_time, source, source_time, fixed, error);
}

bool CompatibleBuffer::canTransform(const std::string & target, const tf2::TimePoint & target_time,
  const std::string & source, const tf2::TimePoint & source_time,
  const std::string & fixed, tf2::Duration timeout, std::string * error) const
{
  return reader_.canTransform(target, target_time, source, source_time, fixed, timeout, error);
}

tf2_ros::TransformStampedFuture CompatibleBuffer::waitForTransform(
  const std::string & target, const std::string & source, const tf2::TimePoint & time,
  const tf2::Duration & timeout, tf2_ros::TransformReadyCallback callback)
{
  return reader_.waitForTransform(target, source, time, timeout, std::move(callback));
}

void CompatibleBuffer::cancel(const tf2_ros::TransformStampedFuture & future)
{
  reader_.cancel(future);
}

void CompatibleBuffer::clear()
{
  reader_.clear();
}

std::vector<std::string> CompatibleBuffer::getAllFrameNames() const
{
  return reader_.getAllFrameNames();
}
}  // namespace tf2_shm_ros
