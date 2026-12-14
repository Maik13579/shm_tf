// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include <gtest/gtest.h>

#include "tf2_shm_bridge/writer.hpp"
#include "tf2_shm_core/buffer.hpp"
#include "tf2_shm_core/direct_ring_writer.hpp"

#include <chrono>
#include <limits>
#include <memory>
#include <stdexcept>
#include <thread>
#include <vector>

namespace
{
namespace msg = geometry_msgs::msg;
using nav_msgs::msg::Odometry;
using tf2_shm::InsertStatus;
using tf2_shm_bridge::Writer;
using tf2_shm_bridge::WriterOptions;

constexpr tf2_shm::Timestamp first = 2000000123;
constexpr tf2_shm::Timestamp second = 3000000123;

msg::Pose pose(double x)
{
  msg::Pose p;
  p.position.x = x;
  p.orientation.z = 0.6;
  p.orientation.w = 0.8;
  return p;
}

Odometry odom(const std::string & child, double x)
{
  Odometry odometry;
  odometry.header.frame_id = "world";
  odometry.header.stamp.sec = 2;
  odometry.header.stamp.nanosec = 123;
  odometry.child_frame_id = child;
  odometry.pose.pose = pose(x);
  odometry.twist.twist.linear.x = 100;
  odometry.pose.covariance[0] = 100;
  return odometry;
}

// Exercise the public library without rclcpp::init, a node or an executor.
class WriterTest : public testing::Test
{
protected:
  void SetUp() override
  {
    owner.shm_namespace = "writer_" + std::to_string(tf2_shm::monotonic_now_ns());
    owner.shm_prefix = "bridge_test";
    owner.max_frames = 16;
    owner.default_capacity = 16;
    owner.direct_writers = {{"a", "world"}, {"b", "world"}, {"c", "world"}};
    graph = std::make_unique<tf2_shm::GraphWriter>(owner);
    options.shm_namespace = owner.shm_namespace;
    options.shm_prefix = owner.shm_prefix;
    tf2_shm::BufferOptions config;
    config.shm_namespace = owner.shm_namespace;
    config.shm_prefix = owner.shm_prefix;
    reader = std::make_unique<tf2_shm::Buffer>(config);
  }

  void check(const std::string & child, tf2_shm::Timestamp stamp, double x)
  {
    const auto sample = reader->lookupTransform("world", child, 0);
    ASSERT_TRUE(sample);
    EXPECT_EQ(sample.timestamp, stamp);
    EXPECT_DOUBLE_EQ(sample.pose.translation.x(), x);
    EXPECT_NEAR(sample.pose.rotation.w(), 0.8, 1e-12);
    EXPECT_NEAR(sample.pose.rotation.z(), 0.6, 1e-12);
  }

  template<class Message, class... Time>
  void checkOverloads(const Message & input, Time... time)
  {
    Writer writer(options);
    ASSERT_TRUE(writer.write(input, time...));
    check("a", first, 1.25);
    auto results = writer.writeBatch(std::vector<Message>{input, input}, time...);
    ASSERT_EQ(results.size(), 2u);
    EXPECT_TRUE(results[0]);
    EXPECT_TRUE(results[1]);
    check("b", first, 1.25);
    check("c", first, 1.25);
  }

  tf2_shm::WriterOptions owner;
  std::unique_ptr<tf2_shm::GraphWriter> graph;
  std::unique_ptr<tf2_shm::Buffer> reader;
  WriterOptions options;
};

TEST_F(WriterTest, AllSevenTypesHaveSingleAndBatchOverloads)
{
  options.child_frame_id = "a";
  options.child_frame_ids = {"b", "c"};
  const auto source = odom("original_child", 1.25);
  msg::PoseStamped stamped;
  stamped.header = source.header;
  stamped.pose = source.pose.pose;
  msg::PoseWithCovarianceStamped covariance;
  covariance.header = source.header;
  covariance.pose = source.pose;
  msg::TransformStamped tf;
  tf.header = source.header;
  tf.child_frame_id = source.child_frame_id;
  tf.transform.translation.x = source.pose.pose.position.x;
  tf.transform.rotation = source.pose.pose.orientation;

  checkOverloads(source);
  checkOverloads(stamped);
  checkOverloads(covariance);
  checkOverloads(tf);
  options.frame_id = "world";
  checkOverloads(source.pose.pose, first);
  checkOverloads(source.pose, first);
  checkOverloads(tf.transform, first);
}

TEST_F(WriterTest, UsesMessageFrameIdsAndIndividualTimestamps)
{
  Writer writer(options);
  auto a = odom("a", 0.5);
  auto b = odom("b", 1.0);
  b.header.stamp.sec = 3;
  auto results = writer.writeBatch(std::vector<Odometry>{a, b});
  ASSERT_EQ(results.size(), 2u);
  EXPECT_EQ(results[0].status, InsertStatus::accepted);
  EXPECT_EQ(results[1].status, InsertStatus::accepted);
  check("a", first, 0.5);
  check("b", second, 1.0);
  EXPECT_EQ(writer.write(a).status, InsertStatus::duplicate);
  a.pose.pose.position.x = 3.0;
  EXPECT_EQ(writer.write(a).status, InsertStatus::conflict);
  a.header.stamp.sec = 1;
  EXPECT_EQ(writer.write(a).status, InsertStatus::older);
  EXPECT_TRUE(writer.writeBatch(std::vector<Odometry>{}).empty());
}

TEST_F(WriterTest, BatchReportsFailuresInOrderAndContinues)
{
  Writer writer(options);
  tf2_shm::DirectRingWriter busy(owner, "world", "b");
  auto wrong = odom("a", 0);
  wrong.header.frame_id = "wrong";
  auto invalid = odom("c", 1);
  invalid.pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  const auto results = writer.writeBatch(std::vector<Odometry>{
    odom("unreserved", 0), wrong, odom("b", 1), invalid, odom("c", 2)});
  ASSERT_EQ(results.size(), 5u);
  EXPECT_FALSE(results[0]);
  EXPECT_FALSE(results[0].status);
  EXPECT_EQ(results[1].status, InsertStatus::conflict);
  EXPECT_EQ(results[2].status, InsertStatus::busy);
  EXPECT_EQ(results[3].status, InsertStatus::invalid);
  EXPECT_EQ(results[4].status, InsertStatus::accepted);
  check("c", first, 2);
}

TEST_F(WriterTest, WrongChildCountRejectsBatchBeforeFirstWrite)
{
  options.child_frame_ids = {"a", "b"};
  options.frame_id = "world";
  Writer writer(options);
  EXPECT_THROW(writer.writeBatch(std::vector<msg::Pose>{pose(2)}, first),
    std::invalid_argument);
  EXPECT_FALSE(reader->canTransform("world", "a", 0));
  EXPECT_NO_THROW(tf2_shm::DirectRingWriter(owner, "world", "a"));
}

TEST_F(WriterTest, ValidatesFramesAndStampsAndSupportsOverrides)
{
  Writer writer(options);
  EXPECT_EQ(writer.write(pose(1), first).status, InsertStatus::invalid);
  EXPECT_EQ(writer.write(odom("", 1)).status, InsertStatus::invalid);
  auto malformed = odom("a", 1);
  malformed.header.stamp.nanosec = 1000000000;
  EXPECT_EQ(writer.write(malformed).status, InsertStatus::invalid);
  options.frame_id = "world";
  options.child_frame_id = "world";
  EXPECT_THROW(Writer{options}, std::invalid_argument);
  options.child_frame_id = "a";
  Writer renamed(options);
  auto input = odom("original_child", 0.25);
  input.header.frame_id = "original_parent";
  EXPECT_TRUE(renamed.write(input));
  check("a", first, 0.25);
}

TEST_F(WriterTest, ReconnectsAfterListenerReplacementAndReleasesClaim)
{
  {
    Writer writer(options);
    ASSERT_TRUE(writer.write(odom("a", 0.75)));
    graph.reset();
    EXPECT_FALSE(writer.write(odom("a", 1.0)));
    graph = std::make_unique<tf2_shm::GraphWriter>(owner);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    ASSERT_TRUE(writer.write(odom("a", 1.5)));
    check("a", first, 1.5);
  }
  EXPECT_NO_THROW(tf2_shm::DirectRingWriter(owner, "world", "a"));
}
}  // namespace
