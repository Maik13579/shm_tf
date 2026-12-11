// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Compare supported queries to the Jazzy TF2 BufferCore implementation.

#include <gtest/gtest.h>
#include <tf2/buffer_core.hpp>

#include <cmath>
#include <unistd.h>

#include "tf2_shm_ros/buffer.hpp"

using tf2_shm::Timestamp;

namespace
{
tf2::TimePoint time_at(Timestamp stamp)
{
  return tf2::TimePoint(tf2::Duration(stamp));
}

struct Pair
{
  static tf2_shm::WriterOptions options()
  {
    tf2_shm::WriterOptions value;
    value.max_frames = 32;
    value.shm_namespace = "comparison_" + std::to_string(getpid()) + "_" +
      std::to_string(tf2_shm::monotonic_now_ns());
    return value;
  }

  tf2_shm::WriterOptions config{options()};
  tf2_shm::GraphWriter writer{config};
  tf2_shm::Buffer buffer{[this] {
      tf2_shm::BufferOptions client;
      client.shm_namespace = config.shm_namespace;
      return client;
    }()};
  tf2::BufferCore reference;

  void insert(const std::string & parent, const std::string & child, Timestamp time, double distance,
    double angle, bool fixed = false)
  {
    const Eigen::Quaterniond rotation(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
    const tf2_shm::Pose pose{rotation, {distance, distance / 2.0, -distance}};
    const auto accepted = writer.insert(parent, child, time, pose, fixed);
    ASSERT_EQ(accepted.status, tf2_shm::InsertStatus::accepted);
    geometry_msgs::msg::TransformStamped message;
    message.header.frame_id = parent;
    message.child_frame_id = child;
    message.header.stamp.nanosec = static_cast<std::uint32_t>(time);
    message.transform.translation.x = pose.translation.x();
    message.transform.translation.y = pose.translation.y();
    message.transform.translation.z = pose.translation.z();
    message.transform.rotation.z = rotation.z();
    message.transform.rotation.w = rotation.w();
    ASSERT_TRUE(reference.setTransform(message, "reference", fixed));
  }
};

void compare(const tf2_shm::Result & result, const geometry_msgs::msg::TransformStamped & expected)
{
  ASSERT_TRUE(result) << tf2_shm::describe(result.status);
  const auto & t = expected.transform.translation;
  const auto & q = expected.transform.rotation;
  EXPECT_TRUE((result.pose.translation - Eigen::Vector3d(t.x, t.y, t.z)).norm() < 1e-12) <<
    result.pose.translation.transpose() << " vs " << t.x << ' ' << t.y << ' ' << t.z;
  EXPECT_NEAR(std::abs(result.pose.rotation.dot(Eigen::Quaterniond(q.w, q.x, q.y, q.z))),
    1.0, 1e-12);
  EXPECT_EQ(result.timestamp, expected.header.stamp.nanosec);
}
}  // namespace

TEST(Compatibility, HistoricalReparentingAndCommonTime)
{
  Pair both;
  both.insert("root", "mount", 1, 2, 0.2, true);
  both.insert("root", "other", 1, 9, 0.4, true);
  both.insert("mount", "moving", 10, 0, 0);
  both.insert("mount", "moving", 20, 2, 0.6);
  both.insert("other", "moving", 30, 4, 1.2);
  both.insert("other", "moving", 40, 6, 1.5);
  both.insert("moving", "sensor", 5, 1, 0.2);
  both.insert("moving", "sensor", 35, 3, 0.8);
  for (const Timestamp time : {0, 10, 15, 20, 25, 30, 32, 35}) {
    for (const auto & [target, source] : {
        std::pair{"root", "sensor"}, std::pair{"sensor", "root"},
        std::pair{"mount", "sensor"}, std::pair{"sensor", "sensor"}})
    {
      compare(both.buffer.lookupTransform(target, source, time),
        both.reference.lookupTransform(target, source, time_at(time)));
    }
  }
  EXPECT_THROW(both.reference.lookupTransform("root", "sensor", time_at(100)),
    tf2::ExtrapolationException);
  EXPECT_EQ(both.buffer.lookupTransform("root", "sensor", 100).status, tf2_shm::Status::future);
}

TEST(Compatibility, FullTimeTravel)
{
  Pair both;
  both.insert("root", "mount", 1, 4, 0.5, true);
  for (Timestamp time : {10, 20, 30, 40}) {
    both.insert("root", "target", time, time, time / 21.0);
    both.insert("mount", "source", time, time * 2, time / 22.0);
  }
  for (const auto source : {"source", "target", "mount"}) {
    for (const auto target_time : {0, 10, 17, 25, 32, 40}) {
      for (const auto source_time : {0, 10, 17, 25, 32, 40}) {
        SCOPED_TRACE(std::string(source) + " " + std::to_string(target_time) + " " + std::to_string(source_time));
        compare(both.buffer.lookupTransform("target", target_time, source, source_time, "root"),
          both.reference.lookupTransform("target", time_at(target_time), source,
            time_at(source_time), "root"));
      }
    }
  }
}
