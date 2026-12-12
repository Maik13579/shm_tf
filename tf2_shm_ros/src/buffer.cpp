// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Convert native lookups to ROS transforms and TF2 error types.

#include "buffer_internal.hpp"

#include <limits>
#include <type_traits>
#include <tf2/exceptions.hpp>

namespace tf2_shm_ros
{
namespace detail
{
using tf2_shm::Result;
using tf2_shm::Status;

// Humble exposes a single extrapolation error. Newer TF2 versions split it by cause.
template<typename Error, typename = void>
struct ExtrapolationErrors
{
  static constexpr auto past = Error::TF2_EXTRAPOLATION_ERROR;
  static constexpr auto future = Error::TF2_EXTRAPOLATION_ERROR;
  static constexpr auto empty = Error::TF2_EXTRAPOLATION_ERROR;
};

template<typename Error>
struct ExtrapolationErrors<Error, std::void_t<
    decltype(Error::TF2_BACKWARD_EXTRAPOLATION_ERROR),
    decltype(Error::TF2_FORWARD_EXTRAPOLATION_ERROR),
    decltype(Error::TF2_NO_DATA_FOR_EXTRAPOLATION_ERROR)>>
{
  static constexpr auto past = Error::TF2_BACKWARD_EXTRAPOLATION_ERROR;
  static constexpr auto future = Error::TF2_FORWARD_EXTRAPOLATION_ERROR;
  static constexpr auto empty = Error::TF2_NO_DATA_FOR_EXTRAPOLATION_ERROR;
};

geometry_msgs::msg::TransformStamped to_transform(
  const Result & result, const std::string & target, const std::string & source)
{
  if (!result) {
    const auto error = std::string(tf2_shm::describe(result.status)) + " (" + source +
      " -> " + target + ")";
    switch (result.status) {
    case Status::ok: break;
    case Status::disconnected:
    case Status::cycle: throw tf2::ConnectivityException(error);
    case Status::past:
    case Status::future:
    case Status::empty: throw tf2::ExtrapolationException(error);
    case Status::timeout: throw tf2::TimeoutException(error);
    case Status::invalid_argument: throw tf2::InvalidArgumentException(error);
      default: throw tf2::LookupException(error);
    }
  }
  geometry_msgs::msg::TransformStamped message;
  auto seconds = result.timestamp / 1000000000;
  auto nanoseconds = result.timestamp % 1000000000;
  if (nanoseconds < 0) {--seconds; nanoseconds += 1000000000;}
  if (seconds < std::numeric_limits<std::int32_t>::min() ||
    seconds > std::numeric_limits<std::int32_t>::max())
  {
    throw tf2::InvalidArgumentException("result is outside the ROS time message range");
  }
  message.header.stamp.sec = static_cast<std::int32_t>(seconds);
  message.header.stamp.nanosec = static_cast<std::uint32_t>(nanoseconds);
  message.header.frame_id = target;
  message.child_frame_id = source;
  const auto & pose = result.pose;
  message.transform.translation.x = pose.translation.x();
  message.transform.translation.y = pose.translation.y();
  message.transform.translation.z = pose.translation.z();
  message.transform.rotation.x = pose.rotation.x();
  message.transform.rotation.y = pose.rotation.y();
  message.transform.rotation.z = pose.rotation.z();
  message.transform.rotation.w = pose.rotation.w();
  return message;
}

bool valid_name(const std::string & name)
{
  return !name.empty() && name.front() != '/';
}

Result check(Result result, std::string * error)
{
  if (error) {*error = result ? "" : tf2_shm::describe(result.status);}
  return result;
}
}  // namespace detail

using detail::to_transform;
using detail::valid_name;
using tf2_shm::Result;
using tf2_shm::Status;

geometry_msgs::msg::TransformStamped Buffer::lookupTransform(const std::string & target,
  const std::string & source, const tf2::TimePoint & time) const
{
  return lookupTransform(target, source, time, tf2::Duration::zero());
}

geometry_msgs::msg::TransformStamped Buffer::lookupTransform(const std::string & target,
  const tf2::TimePoint & target_time, const std::string & source,
  const tf2::TimePoint & source_time, const std::string & fixed) const
{
  return lookupTransform(target, target_time, source, source_time, fixed, tf2::Duration::zero());
}

geometry_msgs::msg::TransformStamped Buffer::lookupTransform(const std::string & target,
  const std::string & source, const tf2::TimePoint & time, tf2::Duration timeout) const
{
  const auto result = valid_name(target) && valid_name(source) ?
    native_->lookupTransform(target, source, time.time_since_epoch().count(), timeout) :
    Result{Status::invalid_argument};
  return to_transform(result, target, source);
}

geometry_msgs::msg::TransformStamped Buffer::lookupTransform(const std::string & target,
  const tf2::TimePoint & target_time, const std::string & source,
  const tf2::TimePoint & source_time, const std::string & fixed, tf2::Duration timeout) const
{
  const auto result = valid_name(target) && valid_name(source) && valid_name(fixed) ?
    native_->lookupTransform(target, target_time.time_since_epoch().count(), source,
      source_time.time_since_epoch().count(), fixed, timeout) :
    Result{Status::invalid_argument};
  return to_transform(result, target, source);
}

bool Buffer::canTransform(const std::string & target, const std::string & source,
  const tf2::TimePoint & time, tf2::Duration timeout, std::string * error) const
{
  const auto result = valid_name(target) && valid_name(source) ?
    native_->lookupTransform(target, source, time.time_since_epoch().count(), timeout) :
    Result{Status::invalid_argument};
  return static_cast<bool>(detail::check(result, error));
}

bool Buffer::canTransform(const std::string & target, const tf2::TimePoint & target_time,
  const std::string & source, const tf2::TimePoint & source_time,
  const std::string & fixed, tf2::Duration timeout, std::string * error) const
{
  const auto result = valid_name(target) && valid_name(source) && valid_name(fixed) ?
    native_->lookupTransform(target, target_time.time_since_epoch().count(), source,
      source_time.time_since_epoch().count(), fixed, timeout) :
    Result{Status::invalid_argument};
  return static_cast<bool>(detail::check(result, error));
}
geometry_msgs::msg::TransformStamped Buffer::lookupTransform(const std::string & target,
  const std::string & source, const rclcpp::Time & time, const rclcpp::Duration & timeout) const
{
  return lookupTransform(target, source, tf2_ros::fromRclcpp(time), tf2_ros::fromRclcpp(timeout));
}

geometry_msgs::msg::TransformStamped Buffer::lookupTransform(const std::string & target,
  const rclcpp::Time & target_time, const std::string & source,
  const rclcpp::Time & source_time, const std::string & fixed,
  const rclcpp::Duration & timeout) const
{
  return lookupTransform(target, tf2_ros::fromRclcpp(target_time), source,
    tf2_ros::fromRclcpp(source_time), fixed, tf2_ros::fromRclcpp(timeout));
}

bool Buffer::canTransform(const std::string & target, const std::string & source,
  const tf2::TimePoint & time, std::string * error) const
{
  return canTransform(target, source, time, tf2::Duration::zero(), error);
}

bool Buffer::canTransform(const std::string & target, const tf2::TimePoint & target_time,
  const std::string & source, const tf2::TimePoint & source_time, const std::string & fixed,
  std::string * error) const
{
  return canTransform(target, target_time, source, source_time, fixed, tf2::Duration::zero(), error);
}

bool Buffer::canTransform(const std::string & target, const std::string & source,
  const rclcpp::Time & time, const rclcpp::Duration & timeout, std::string * error) const
{
  return canTransform(target, source, tf2_ros::fromRclcpp(time), tf2_ros::fromRclcpp(timeout), error);
}

bool Buffer::canTransform(const std::string & target, const rclcpp::Time & target_time,
  const std::string & source, const rclcpp::Time & source_time, const std::string & fixed,
  const rclcpp::Duration & timeout, std::string * error) const
{
  return canTransform(target, tf2_ros::fromRclcpp(target_time), source,
    tf2_ros::fromRclcpp(source_time), fixed, tf2_ros::fromRclcpp(timeout), error);
}

geometry_msgs::msg::VelocityStamped Buffer::lookupVelocity(const std::string & tracking,
  const std::string & observation, const tf2::TimePoint & time,
  const tf2::Duration & interval) const
{
  return lookupVelocity(tracking, observation, observation, tf2::Vector3(0, 0, 0), tracking,
    time, interval);
}

geometry_msgs::msg::VelocityStamped Buffer::lookupVelocity(const std::string & tracking,
  const std::string & observation, const std::string & reference, const tf2::Vector3 & point,
  const std::string & point_frame, const tf2::TimePoint & time,
  const tf2::Duration & interval) const
{
  const auto result = native().lookupVelocity(tracking, observation, reference,
    {point.x(), point.y(), point.z()}, point_frame, time.time_since_epoch().count(), interval);
  geometry_msgs::msg::VelocityStamped response;
  response.header = to_transform({result.status, {}, result.timestamp}, reference, tracking).header;
  response.body_frame_id = tracking;
  auto & velocity = response.velocity;
  velocity.linear.x = result.linear.x();
  velocity.linear.y = result.linear.y();
  velocity.linear.z = result.linear.z();
  velocity.angular.x = result.angular.x();
  velocity.angular.y = result.angular.y();
  velocity.angular.z = result.angular.z();
  return response;
}

geometry_msgs::msg::VelocityStamped Buffer::lookupVelocity(const std::string & tracking,
  const std::string & observation, const rclcpp::Time & time,
  const rclcpp::Duration & interval) const
{
  return lookupVelocity(tracking, observation, tf2_ros::fromRclcpp(time),
    tf2_ros::fromRclcpp(interval));
}

geometry_msgs::msg::VelocityStamped Buffer::lookupVelocity(const std::string & tracking,
  const std::string & observation, const std::string & reference, const tf2::Vector3 & point,
  const std::string & point_frame, const rclcpp::Time & time, const rclcpp::Duration & interval) const
{
  return lookupVelocity(tracking, observation, reference, point, point_frame,
    tf2_ros::fromRclcpp(time), tf2_ros::fromRclcpp(interval));
}

void Buffer::clear() {native_->clearCache();}

std::vector<std::string> Buffer::getAllFrameNames() const
{
  // RViz enumerates names for its frame selectors. The registry already has
  // the names, so this should not map the individual histories.
  std::vector<tf2_shm::FrameInfo> frames;
  if (native_->frameTopology(frames) != Status::ok) {return {};}
  std::vector<std::string> names;
  names.reserve(frames.size());
  for (auto & frame : frames) {names.push_back(std::move(frame.name));}
  return names;
}

void Buffer::_getFrameStrings(std::vector<std::string> & names) const {names = getAllFrameNames();}
bool Buffer::_frameExists(const std::string & frame) const {return bool(native_->getFrameId(frame));}

bool Buffer::_getParent(const std::string & frame, tf2::TimePoint time, std::string & parent) const
{
  const auto handle = native_->getParent(native_->getFrameId(frame), time.time_since_epoch().count());
  if (!handle) {return false;}
  const auto entries = native_->frameHistory();
  if (handle.id > entries.size()) {return false;}
  const auto & name = entries[handle.id - 1].frame.name;
  if (native_->getFrameId(name).generation != handle.generation) {return false;}
  parent = name;
  return true;
}
void Buffer::_chainAsVector(const std::string & target, tf2::TimePoint target_time,
  const std::string & source, tf2::TimePoint source_time, const std::string & fixed,
  std::vector<std::string> & output) const
{
  const auto status = native().frameChain(target, target_time.time_since_epoch().count(),
    source, source_time.time_since_epoch().count(), fixed, output);
  if (status != Status::ok) {(void)to_transform({status}, target, source);}
}

tf2::CompactFrameID Buffer::_lookupFrameNumber(const std::string & name) const
{
  return native().getFrameId(name).id;
}

tf2::CompactFrameID Buffer::_validateFrameId(const char * function, const std::string & frame) const
{
  if (!valid_name(frame)) {throw tf2::InvalidArgumentException(std::string(function) + ": " + frame);}
  const auto id = _lookupFrameNumber(frame);
  if (!id) {throw tf2::LookupException(std::string(function) + ": unknown frame " + frame);}
  return id;
}

tf2::TF2Error Buffer::_getLatestCommonTime(tf2::CompactFrameID target,
  tf2::CompactFrameID source, tf2::TimePoint & time, std::string * error) const
{
  using Error = tf2::TF2Error;
  const auto entries = native().frameHistory();
  if (!target || !source || target > entries.size() || source > entries.size()) {
    if (error) {*error = "unknown frame ID";}
    return Error::TF2_LOOKUP_ERROR;
  }
  const auto result = native().lookupTransform(
      entries[target - 1].frame.name, entries[source - 1].frame.name, 0);
  if (error) {*error = result ? "" : tf2_shm::describe(result.status);}
  switch (result.status) {
    case Status::ok:
      time = tf2::TimePoint(tf2::Duration(result.timestamp));
      return Error::TF2_NO_ERROR;
    case Status::disconnected:
    case Status::cycle: return Error::TF2_CONNECTIVITY_ERROR;
    case Status::past: return detail::ExtrapolationErrors<Error>::past;
    case Status::future: return detail::ExtrapolationErrors<Error>::future;
    case Status::empty: return detail::ExtrapolationErrors<Error>::empty;
    default: return Error::TF2_LOOKUP_ERROR;
  }
}

tf2::Duration Buffer::getCacheLength() const
{
  long double longest = 0;
  for (const auto & entry : native().frameHistory()) {
    if (entry.history.retained) {
      longest = std::max(longest,
          static_cast<long double>(entry.history.newest) - entry.history.oldest);
    }
  }
  return longest >= tf2::Duration::max().count() ? tf2::Duration::max() :
         tf2::Duration(static_cast<tf2::Duration::rep>(longest));
}
}  // namespace tf2_shm_ros
