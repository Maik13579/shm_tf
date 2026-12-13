// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include <string>

#include <laser_geometry/laser_geometry.hpp>
#include <tf2/buffer_core_interface.hpp>

namespace tf2_shm_rviz::displays
{
tf2::Duration scanDuration(const sensor_msgs::msg::LaserScan & scan);

/// Project a scan using the active transformer, with the same endpoint interpolation as RViz.
void projectScan(laser_geometry::LaserProjection & projector,
  tf2::BufferCoreInterface & transformer, const std::string & target,
  const sensor_msgs::msg::LaserScan & scan, sensor_msgs::msg::PointCloud2 & cloud);
}  // namespace tf2_shm_rviz::displays
