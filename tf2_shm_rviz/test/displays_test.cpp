// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include <array>
#include <limits>
#include <string>
#include <unistd.h>

#include <QApplication>
#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>
#include <rviz_common/display.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/buffer_core.hpp>

#include "../src/displays/laser_scan_projection.hpp"
#include "tf2_shm_core/graph.hpp"
#include "tf2_shm_ros/buffer.hpp"

namespace
{
TEST(Displays, RegistersBothStockAndAdaptedDisplaysWithMatchingControls)
{
  qputenv("QT_QPA_PLATFORM", "offscreen");
  int argc = 1;
  char test_name[] = "displays_test";
  char * argv[] = {test_name, nullptr};
  QApplication application(argc, argv);
  pluginlib::ClassLoader<rviz_common::Display> loader("rviz_common", "rviz_common::Display");
  unsigned stock_count = 0;
  for (const auto & id : loader.getDeclaredClasses()) {
    if (id.rfind("rviz_default_plugins/", 0) != 0) {continue;}
    SCOPED_TRACE(id);
    ++stock_count;
    EXPECT_TRUE(loader.isClassAvailable(id));
  }
  EXPECT_GE(stock_count, 31U);

  const auto compare = [&](const std::string & display, std::initializer_list<const char *> names) {
      auto stock = loader.createUniqueInstance("rviz_default_plugins/" + display);
      const auto adapted_id = "tf2_shm_rviz/" + display + " (tf2_shm)";
      EXPECT_NE(loader.getName(adapted_id), loader.getName("rviz_default_plugins/" + display));
      auto adapted = loader.createUniqueInstance(adapted_id);
      for (const auto name : names) {
        SCOPED_TRACE(display + ": " + name);
        auto * stock_property = stock->subProp(name);
        auto * adapted_property = adapted->subProp(name);
        EXPECT_EQ(stock_property->getName(), QString(name));
        EXPECT_EQ(adapted_property->getName(), QString(name));
        EXPECT_EQ(adapted_property->getValue(), stock_property->getValue());
      }
    };
  compare("TF", {"Show Names", "Show Axes", "Show Arrows", "Marker Scale", "Frame Timeout", "Tree"});
  compare("RobotModel", {"Description Source", "TF Prefix", "Visual Enabled", "Collision Enabled"});
  compare("LaserScan", {"Topic", "Style", "Alpha", "Selectable"});
}

TEST(Displays, SharedMemoryScanMatchesStockProjectionDuringMotion)
{
  tf2_shm::WriterOptions options;
  options.shm_namespace = "rviz_scan_" + std::to_string(getpid()) + "_" +
    std::to_string(tf2_shm::monotonic_now_ns());
  tf2_shm::GraphWriter writer(options);
  tf2_shm_ros::BufferOptions client;
  client.shm_namespace = options.shm_namespace;
  tf2_shm_ros::Buffer shared(client);
  tf2::BufferCore stock;

  for (int i = 0; i < 2; ++i) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "map";
    tf.child_frame_id = "laser";
    tf.header.stamp.sec = 1;
    tf.header.stamp.nanosec = i * 500000000;
    const Eigen::Quaterniond rotation(Eigen::AngleAxisd(i * 0.6, Eigen::Vector3d::UnitZ()));
    const Eigen::Vector3d translation(i * 1.0, i * 0.5, 0.0);
    tf.transform.translation.x = translation.x();
    tf.transform.translation.y = translation.y();
    tf.transform.rotation.z = rotation.z();
    tf.transform.rotation.w = rotation.w();
    ASSERT_TRUE(stock.setTransform(tf, "test"));
    ASSERT_EQ(writer.insert("map", "laser", rclcpp::Time(tf.header.stamp).nanoseconds(),
      {rotation, translation}).status, tf2_shm::InsertStatus::accepted);
  }

  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "laser";
  scan.header.stamp.sec = 1;
  scan.angle_min = -0.5f;
  scan.angle_max = 0.5f;
  scan.angle_increment = 0.25f;
  scan.time_increment = 0.125f;
  scan.range_min = 0.1f;
  scan.range_max = 10.0f;
  scan.ranges = {1.0f, std::numeric_limits<float>::infinity(), 2.0f, 3.0f, 4.0f};
  scan.intensities = {2, 4, 6, 8, 10};

  laser_geometry::LaserProjection projector;
  sensor_msgs::msg::PointCloud2 expected, actual;
  projector.transformLaserScanToPointCloud("map", scan, expected, stock, -1,
    laser_geometry::channel_option::Intensity);
  tf2_shm_rviz::displays::projectScan(projector, shared, "map", scan, actual);
  EXPECT_EQ(actual.header, expected.header);
  ASSERT_EQ(actual.width, 4U);
  ASSERT_EQ(actual.width, expected.width);
  ASSERT_EQ(actual.fields, expected.fields);
  EXPECT_EQ(actual.row_step, expected.row_step);
  for (const auto * field : {"x", "y", "z", "intensity"}) {
    sensor_msgs::PointCloud2ConstIterator<float> reference(expected, field), value(actual, field);
    for (unsigned i = 0; i < actual.width; ++i, ++value, ++reference) {
      EXPECT_NEAR(*value, *reference, 1e-5) << field << " at index " << i;
    }
  }

  scan.ranges.assign(scan.ranges.size(), std::numeric_limits<float>::infinity());
  projector.transformLaserScanToPointCloud("map", scan, expected, stock, -1,
    laser_geometry::channel_option::Intensity);
  tf2_shm_rviz::displays::projectScan(projector, shared, "map", scan, actual);
  EXPECT_EQ(actual.width, 0U);
  EXPECT_EQ(actual.fields, expected.fields);
  EXPECT_EQ(actual.point_step, expected.point_step);
}
}  // namespace
