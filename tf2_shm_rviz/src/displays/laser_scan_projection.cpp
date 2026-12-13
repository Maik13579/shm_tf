// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include "laser_scan_projection.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <stdexcept>

#include <rclcpp/time.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace tf2_shm_rviz::displays
{
tf2::Duration scanDuration(const sensor_msgs::msg::LaserScan & scan)
{
  if (scan.ranges.size() < 2 || !std::isfinite(scan.time_increment) || scan.time_increment <= 0) {
    return tf2::Duration::zero();
  }
  const double seconds = static_cast<double>(scan.ranges.size() - 1) * scan.time_increment;
  if (seconds >= std::chrono::duration<double>(tf2::Duration::max()).count()) {
    throw std::invalid_argument("LaserScan duration exceeds the transform time range");
  }
  return std::chrono::duration_cast<tf2::Duration>(std::chrono::duration<double>(seconds));
}

void projectScan(laser_geometry::LaserProjection & projector,
  tf2::BufferCoreInterface & transformer, const std::string & target,
  const sensor_msgs::msg::LaserScan & scan, sensor_msgs::msg::PointCloud2 & cloud)
{
  // Keep the original beam indices after the projector removes invalid ranges.
  projector.projectLaser(scan, cloud, -1,
    laser_geometry::channel_option::Intensity | laser_geometry::channel_option::Index);
  cloud.header.frame_id = target;

  // laser_geometry appends the requested index after XYZ and the optional intensity.
  if (cloud.fields.back().name != "index" ||
    cloud.fields.back().offset + sizeof(std::int32_t) != cloud.point_step)
  {
    throw std::runtime_error("unexpected laser_geometry index layout");
  }
  const auto input_step = cloud.point_step;
  const auto output_step = cloud.fields.back().offset;
  if (!cloud.width) {
    cloud.fields.pop_back();
    cloud.point_step = output_step;
    return;
  }

  const auto duration = scanDuration(scan);
  const auto stamp = rclcpp::Time(scan.header.stamp);
  const auto begin = tf2::TimePoint(tf2::Duration(stamp.nanoseconds()));
  const auto end_stamp = stamp + rclcpp::Duration(duration);
  const auto end = tf2::TimePoint(tf2::Duration(end_stamp.nanoseconds()));
  tf2::Transform start_pose, end_pose;
  tf2::fromMsg(transformer.lookupTransform(target, scan.header.frame_id, begin).transform, start_pose);
  end_pose = start_pose;
  if (duration != tf2::Duration::zero()) {
    tf2::fromMsg(transformer.lookupTransform(target, scan.header.frame_id, end).transform, end_pose);
  }

  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  sensor_msgs::PointCloud2ConstIterator<std::int32_t> index(cloud, "index");
  for (std::size_t i = 0; i < cloud.width; ++i, ++index, ++x, ++y, ++z) {
    const double fraction = duration != tf2::Duration::zero() ?
      static_cast<double>(*index) / (scan.ranges.size() - 1) : 0.0;
    const tf2::Transform pose(start_pose.getRotation().slerp(end_pose.getRotation(), fraction),
      start_pose.getOrigin().lerp(end_pose.getOrigin(), fraction));
    const auto point = pose * tf2::Vector3(*x, *y, *z);
    *x = static_cast<float>(point.x());
    *y = static_cast<float>(point.y());
    *z = static_cast<float>(point.z());
    // Drop the internal index channel to match the stock display's cloud schema.
    std::memmove(cloud.data.data() + i * output_step, cloud.data.data() + i * input_step, output_step);
  }
  cloud.fields.pop_back();
  cloud.point_step = output_step;
  cloud.row_step = output_step * cloud.width;
  cloud.data.resize(cloud.row_step);
}
}  // namespace tf2_shm_rviz::displays
