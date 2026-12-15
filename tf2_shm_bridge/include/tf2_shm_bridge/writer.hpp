// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_shm_core/registry.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace tf2_shm_bridge
{
struct WriterOptions : tf2_shm::NamespaceOptions
{
  /// Nonempty names override message frames without transforming coordinates.
  std::string frame_id;
  std::string child_frame_id;
  /// Optional per-index child overrides for writeBatch, in input order.
  std::vector<std::string> child_frame_ids;
};

struct WriteResult
{
  /// Empty when no listener or reservation was found, or opening the ring threw.
  std::optional<tf2_shm::InsertStatus> status;
  std::string error;

  /// True for accepted samples and identical duplicates.
  explicit operator bool() const noexcept;
  const char * description() const noexcept;
};

/// Writes directly to listener-reserved dynamic rings. No rclcpp initialization
/// is required. Claims are reused until this object dies or the graph restarts.
class Writer
{
public:
  explicit Writer(WriterOptions options = {});
  ~Writer();
  Writer(const Writer &) = delete;
  Writer & operator=(const Writer &) = delete;

  /// Use the original measurement time. Only the pose enters the TF history.
  WriteResult write(const nav_msgs::msg::Odometry & msg);
  WriteResult write(const geometry_msgs::msg::PoseStamped & msg);
  WriteResult write(const geometry_msgs::msg::PoseWithCovarianceStamped & msg);
  WriteResult write(const geometry_msgs::msg::TransformStamped & msg);

  /// For messages without headers, supply the measurement time in nanoseconds.
  WriteResult write(const geometry_msgs::msg::Pose & msg, tf2_shm::Timestamp stamp);
  WriteResult write(const geometry_msgs::msg::PoseWithCovariance & msg, tf2_shm::Timestamp stamp);
  WriteResult write(const geometry_msgs::msg::Transform & msg, tf2_shm::Timestamp stamp);

  /// Return one result per input. Each ring is committed independently.
  /// A nonempty child_frame_ids list must match the input length.
  std::vector<WriteResult> writeBatch(
    const std::vector<nav_msgs::msg::Odometry> & messages);
  std::vector<WriteResult> writeBatch(
    const std::vector<geometry_msgs::msg::PoseStamped> & messages);
  std::vector<WriteResult> writeBatch(
    const std::vector<geometry_msgs::msg::PoseWithCovarianceStamped> & messages);
  std::vector<WriteResult> writeBatch(
    const std::vector<geometry_msgs::msg::TransformStamped> & messages);
  std::vector<WriteResult> writeBatch(
    const std::vector<geometry_msgs::msg::Pose> & messages, tf2_shm::Timestamp stamp);
  std::vector<WriteResult> writeBatch(
    const std::vector<geometry_msgs::msg::PoseWithCovariance> & messages, tf2_shm::Timestamp stamp);
  std::vector<WriteResult> writeBatch(
    const std::vector<geometry_msgs::msg::Transform> & messages, tf2_shm::Timestamp stamp);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace tf2_shm_bridge
