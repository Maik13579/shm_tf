// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Declare the RViz adapter for the shared-memory TF buffer.

#pragma once

#include <memory>
#include <string>
#include <vector>

#include <rviz_common/transformation/frame_transformer.hpp>

#include "tf2_shm_ros/buffer.hpp"

namespace tf2_shm_rviz
{

/// Expose a read-only shared TF buffer through RViz's transformer interface.
class SharedMemoryTransformer final : public rviz_common::transformation::FrameTransformer
{
public:
  void initialize(
    rviz_common::ros_integration::RosNodeAbstractionIface::WeakPtr rviz_node,
    rclcpp::Clock::SharedPtr clock) override;

  void clear() override;
  std::vector<std::string> getAllFrameNames() const override;
  bool frameHasProblems(const std::string & frame, std::string & error) const override;
  rviz_common::transformation::TransformationLibraryConnector::WeakPtr getConnector() override;
  bool getParent(const std::string & frame, std::string & parent) const;

  geometry_msgs::msg::PoseStamped transform(
    const geometry_msgs::msg::PoseStamped & pose, const std::string & target) override;
  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const std::string & source,
    const tf2::TimePoint & time) const override;
  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const tf2::TimePoint & target_time,
    const std::string & source, const tf2::TimePoint & source_time,
    const std::string & fixed) const override;
  bool canTransform(
    const std::string & target, const std::string & source,
    const tf2::TimePoint & time, std::string * error) const override;
  bool canTransform(
    const std::string & target, const tf2::TimePoint & target_time,
    const std::string & source, const tf2::TimePoint & source_time,
    const std::string & fixed, std::string * error) const override;

  tf2_ros::TransformStampedFuture waitForTransform(
    const std::string & target, const std::string & source,
    const tf2::TimePoint & time, const tf2::Duration & timeout,
    tf2_ros::TransformReadyCallback callback) override;
  void cancel(const tf2_ros::TransformStampedFuture & future) override;

private:
  std::unique_ptr<tf2_shm_ros::Buffer> buffer_;
};

}  // namespace tf2_shm_rviz
