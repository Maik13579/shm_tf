// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Declare the ROS TF2 reader and asynchronous compatibility APIs.

#pragma once

#include <functional>
#include <geometry_msgs/msg/velocity_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/buffer_core_interface.hpp>
#include <tf2_ros/async_buffer_interface.hpp>
#include <tf2_ros/buffer_interface.hpp>
#include <tf2_ros/create_timer_interface.hpp>

#include "shm_tf_core/buffer.hpp"

namespace shm_tf_ros
{
using BufferOptions = shm_tf::BufferOptions;

/// Read-only TF2 interface over shared memory, including the interfaces used by MessageFilter.
class Buffer final : public tf2_ros::BufferInterface,
  public tf2::BufferCoreInterface, public tf2_ros::AsyncBufferInterface
{
public:
  using SharedPtr = std::shared_ptr<Buffer>;
  explicit Buffer(BufferOptions options = {});
  /// Obtain the domain ID from the node and use its executor for deferred callbacks.
  explicit Buffer(rclcpp::Node & node, BufferOptions options = {});
  /// Compatibility constructor. Retention is set by the listener's ring capacities.
  explicit Buffer(rclcpp::Clock::SharedPtr clock,
    tf2::Duration cache_time = tf2::Duration(tf2::BUFFER_CORE_DEFAULT_CACHE_TIME),
    rclcpp::Node::SharedPtr node = {}, const rclcpp::QoS & qos = rclcpp::ServicesQoS());
  ~Buffer() override;

  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const std::string & source,
    const tf2::TimePoint & time) const override;
  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const std::string & source, const tf2::TimePoint & time,
    tf2::Duration timeout) const override;
  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const tf2::TimePoint & target_time,
    const std::string & source, const tf2::TimePoint & source_time,
    const std::string & fixed) const override;
  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const tf2::TimePoint & target_time,
    const std::string & source, const tf2::TimePoint & source_time,
    const std::string & fixed, tf2::Duration timeout) const override;

  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const std::string & source, const rclcpp::Time & time,
    const rclcpp::Duration & timeout = rclcpp::Duration::from_nanoseconds(0)) const;
  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const rclcpp::Time & target_time,
    const std::string & source, const rclcpp::Time & source_time, const std::string & fixed,
    const rclcpp::Duration & timeout = rclcpp::Duration::from_nanoseconds(0)) const;

  bool canTransform(const std::string & target, const std::string & source,
    const tf2::TimePoint & time, std::string * error = nullptr) const override;
  bool canTransform(const std::string & target, const std::string & source,
    const tf2::TimePoint & time, tf2::Duration timeout,
    std::string * error = nullptr) const override;
  bool canTransform(const std::string & target, const tf2::TimePoint & target_time,
    const std::string & source, const tf2::TimePoint & source_time,
    const std::string & fixed, std::string * error = nullptr) const override;
  bool canTransform(const std::string & target, const tf2::TimePoint & target_time,
    const std::string & source, const tf2::TimePoint & source_time, const std::string & fixed,
    tf2::Duration timeout, std::string * error = nullptr) const override;
  bool canTransform(const std::string & target, const std::string & source,
    const rclcpp::Time & time,
    const rclcpp::Duration & timeout = rclcpp::Duration::from_nanoseconds(0),
    std::string * error = nullptr) const;
  bool canTransform(const std::string & target, const rclcpp::Time & target_time,
    const std::string & source, const rclcpp::Time & source_time, const std::string & fixed,
    const rclcpp::Duration & timeout = rclcpp::Duration::from_nanoseconds(0),
    std::string * error = nullptr) const;

  geometry_msgs::msg::VelocityStamped lookupVelocity(const std::string & tracking,
    const std::string & observation, const tf2::TimePoint & time,
    const tf2::Duration & interval) const;
  geometry_msgs::msg::VelocityStamped lookupVelocity(const std::string & tracking,
    const std::string & observation, const std::string & reference, const tf2::Vector3 & point,
    const std::string & point_frame, const tf2::TimePoint & time,
    const tf2::Duration & interval) const;

  geometry_msgs::msg::VelocityStamped lookupVelocity(const std::string & tracking,
    const std::string & observation, const rclcpp::Time & time,
    const rclcpp::Duration & interval) const;
  geometry_msgs::msg::VelocityStamped lookupVelocity(const std::string & tracking,
    const std::string & observation, const std::string & reference, const tf2::Vector3 & point,
    const std::string & point_frame, const rclcpp::Time & time,
    const rclcpp::Duration & interval) const;

  /// Complete immediately for a ready transform, or wait in the background.
  tf2_ros::TransformStampedFuture waitForTransform(const std::string & target,
    const std::string & source, const tf2::TimePoint & time, const tf2::Duration & timeout,
    tf2_ros::TransformReadyCallback callback) override;
  tf2_ros::TransformStampedFuture waitForTransform(const std::string & target,
    const std::string & source, const rclcpp::Time & time, const rclcpp::Duration & timeout,
    tf2_ros::TransformReadyCallback callback);

  /// Observe both legs of a time-travel lookup under one deadline and cancellation handle.
  tf2_ros::TransformStampedFuture waitForTransform(const std::string & target,
    const tf2::TimePoint & target_time, const std::string & source,
    const tf2::TimePoint & source_time, const std::string & fixed,
    const tf2::Duration & timeout, tf2_ros::TransformReadyCallback callback);
  tf2_ros::TransformStampedFuture waitForTransform(const std::string & target,
    const rclcpp::Time & target_time, const std::string & source,
    const rclcpp::Time & source_time, const std::string & fixed,
    const rclcpp::Duration & timeout, tf2_ros::TransformReadyCallback callback);

  /// Suppress delivery of a pending callback and release its lookup.
  void cancel(const tf2_ros::TransformStampedFuture & future) override;
  /// Use the caller's executor for deferred callback delivery.
  void setCreateTimerInterface(tf2_ros::CreateTimerInterface::SharedPtr timer);

  /// Clear client-side caches. Histories belong to the listener.
  void clear() override;
  std::vector<std::string> getAllFrameNames() const override;
  std::string allFramesAsYAML(tf2::TimePoint current_time = tf2::TimePointZero) const;
  std::string allFramesAsString() const;
  std::string _allFramesAsDot(tf2::TimePoint current_time = tf2::TimePointZero) const;
  bool _frameExists(const std::string & frame) const;
  bool _getParent(const std::string & frame, tf2::TimePoint time, std::string & parent) const;
  void _getFrameStrings(std::vector<std::string> & names) const;

  void _chainAsVector(const std::string & target, tf2::TimePoint target_time,
    const std::string & source, tf2::TimePoint source_time, const std::string & fixed,
    std::vector<std::string> & output) const;
  tf2::CompactFrameID _lookupFrameNumber(const std::string & name) const;
  tf2::CompactFrameID _validateFrameId(const char * function, const std::string & frame) const;
  tf2::TF2Error _getLatestCommonTime(tf2::CompactFrameID target, tf2::CompactFrameID source,
    tf2::TimePoint & time, std::string * error) const;
  tf2::Duration getCacheLength() const;

#ifdef SHM_TF_ROS_PRIVATE_TF2_CALLBACK
  enum class TransformableResult {TransformAvailable, TransformFailure};
  using TransformableCallback = std::function<void(tf2::TransformableRequestHandle,
    const std::string &, const std::string &, tf2::TimePoint, TransformableResult)>;
#else
  using TransformableResult = tf2::TransformableResult;
  using TransformableCallback = tf2::BufferCore::TransformableCallback;
#endif
  tf2::TransformableRequestHandle addTransformableRequest(const TransformableCallback & callback,
    const std::string & target, const std::string & source, tf2::TimePoint time);
  void cancelTransformableRequest(tf2::TransformableRequestHandle handle);

  /// The reader cannot insert data. This returns false for TF2 callers that try.
  bool setTransform(const geometry_msgs::msg::TransformStamped &, const std::string &, bool = false)
  {return false;}
  void setUsingDedicatedThread(bool value) noexcept {using_dedicated_thread_.store(value);}
  bool isUsingDedicatedThread() const noexcept {return using_dedicated_thread_.load();}

  /// Access frame handles, preloading, matrix lookups, and batch operations.
  shm_tf::Buffer & native() noexcept {return *native_;}
  const shm_tf::Buffer & native() const noexcept {return *native_;}

private:
  friend class CompatibleBuffer;
  Buffer(rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
    rclcpp::node_interfaces::NodeTimersInterface::SharedPtr timers, BufferOptions options,
    rclcpp::CallbackGroup::SharedPtr group);
  struct AsyncState;
  tf2_ros::TransformStampedFuture wait(const std::string & target, const std::string & source,
    const tf2::TimePoint & time, const tf2::Duration & timeout,
    tf2_ros::TransformReadyCallback callback, const std::string * fixed,
    const tf2::TimePoint & target_time);
  Buffer(BufferOptions options, rclcpp::Context::SharedPtr context);
  void bind_shutdown(rclcpp::Context::SharedPtr context);
  std::shared_ptr<shm_tf::Buffer> native_;
  std::shared_ptr<AsyncState> async_;
  rclcpp::ServiceBase::SharedPtr frames_service_;
  std::weak_ptr<rclcpp::Context> context_;
  rclcpp::OnShutdownCallbackHandle shutdown_handle_;
  std::atomic<bool> using_dedicated_thread_{false};
};
}  // namespace shm_tf_ros
