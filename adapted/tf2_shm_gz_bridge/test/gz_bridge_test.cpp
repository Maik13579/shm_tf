// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include "../src/gz_bridge.hpp"

#include <gtest/gtest.h>

#include "gz/msgs/pose_v.pb.h"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/utilities.hpp"
#include "ros_gz_bridge/convert/tf2_msgs.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_shm_core/buffer.hpp"
#include "tf2_shm_core/direct_ring_writer.hpp"

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace
{
using namespace std::chrono_literals;
using tf2_shm_gz_bridge::GzBridge;
using Message = tf2_msgs::msg::TFMessage;
using Poses = gz::msgs::Pose_V;

void add_pose(Poses & poses, const std::string & parent, const std::string & child,
  int seconds, double x)
{
  auto * pose = poses.add_pose();
  auto * header = pose->mutable_header();
  header->mutable_stamp()->set_sec(seconds);
  header->mutable_stamp()->set_nsec(123);
  auto * frame = header->add_data();
  frame->set_key("frame_id");
  frame->add_value(parent);
  auto * link = header->add_data();
  link->set_key("child_frame_id");
  link->add_value(child);
  pose->mutable_position()->set_x(x);
  pose->mutable_orientation()->set_w(0.8);
  pose->mutable_orientation()->set_z(0.6);
}

class BridgeTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    options.arguments({"--ros-args", "-r", "/tf:=" + topic});
    options.append_parameter_override("gz.topic", topic);
    options.append_parameter_override("common.shm_namespace", id);
    options.append_parameter_override("common.shm_prefix", "gz_test");
    owner.shm_namespace = id;
    owner.shm_prefix = "gz_test";
    owner.max_frames = 16;
    owner.default_capacity = 16;
    owner.direct_writers = {{"base", "odom"}, {"wheel", "base"}};
    tf2_shm::BufferOptions config;
    config.shm_namespace = id;
    config.shm_prefix = "gz_test";
    graph = std::make_unique<tf2_shm::GraphWriter>(owner);
    reader = std::make_unique<tf2_shm::Buffer>(config);
    executor.add_node(observer);
  }

  template<class Predicate>
  bool until(Predicate ready)
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      if (ready()) {return true;}
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }

  const std::string id = "gz_" + std::to_string(tf2_shm::monotonic_now_ns());
  const std::string topic = "/" + id + "/tf";
  tf2_shm::WriterOptions owner;
  std::unique_ptr<tf2_shm::GraphWriter> graph;
  std::unique_ptr<tf2_shm::Buffer> reader;
  rclcpp::NodeOptions options;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Node::SharedPtr observer = std::make_shared<rclcpp::Node>("observer_" + id);
  gz::transport::Node source;
};

TEST_F(BridgeTest, MirrorsOneUpstreamBatchAfterWritingReservedEdges)
{
  Message::ConstSharedPtr received;
  int batches = 0;
  auto sub = observer->create_subscription<Message>(topic, 10,
    [&](Message::ConstSharedPtr msg) {
      EXPECT_TRUE(reader->canTransform("odom", "base", 2000000123LL));
      EXPECT_TRUE(reader->canTransform("base", "wheel", 3000000123LL));
      received = std::move(msg);
      ++batches;
    });
  auto bridge = std::make_shared<GzBridge>(options);
  auto pub = source.Advertise<Poses>(topic);
  ASSERT_TRUE(until([&] {return pub.HasConnections() && sub->get_publisher_count() == 1;}));

  Poses poses;
  add_pose(poses, "odom", "base", 2, 1.25);
  add_pose(poses, "base", "camera", 2, 0.3);  // Ordinary ROS-only edge.
  add_pose(poses, "base", "wheel", 3, 0.4);
  Message expected;
  ros_gz_bridge::convert_gz_to_ros(poses, expected);
  ASSERT_TRUE(pub.Publish(poses));
  ASSERT_TRUE(until([&] {return received != nullptr;}));
  EXPECT_EQ(*received, expected);
  EXPECT_EQ(batches, 1);
  EXPECT_FALSE(reader->canTransform("base", "camera", 0));
  const auto base = reader->lookupTransform("odom", "base", 0);
  ASSERT_TRUE(base);
  EXPECT_EQ(base.timestamp, 2000000123LL);
  EXPECT_DOUBLE_EQ(base.pose.translation.x(), 1.25);
  EXPECT_NEAR(base.pose.rotation.w(), 0.8, 1e-12);
  EXPECT_NEAR(base.pose.rotation.z(), 0.6, 1e-12);
}

TEST_F(BridgeTest, ShmOnlyContinuesPastMissingAndBusyRingsAndReleasesClaim)
{
  options.append_parameter_override("ros.publish_dynamic", false);
  tf2_shm::DirectRingWriter busy(owner, "odom", "base");
  auto bridge = std::make_shared<GzBridge>(options);
  auto pub = source.Advertise<Poses>(topic);
  ASSERT_TRUE(until([&] {return pub.HasConnections();}));
  EXPECT_EQ(observer->count_publishers(topic), 0u);
  Poses poses;
  add_pose(poses, "base", "camera", 1, 0.1);
  add_pose(poses, "odom", "base", 1, 0.2);
  add_pose(poses, "base", "wheel", 1, 0.3);
  ASSERT_TRUE(pub.Publish(poses));
  ASSERT_TRUE(until([&] {return reader->canTransform("base", "wheel", 1000000123LL);}));
  EXPECT_FALSE(reader->canTransform("base", "camera", 0));
  EXPECT_FALSE(reader->canTransform("odom", "base", 0));
  EXPECT_EQ(busy.insert(1, tf2_shm::Pose{}), tf2_shm::InsertStatus::accepted);
  bridge.reset();
  ASSERT_TRUE(until([&] {return !pub.HasConnections();}));
  EXPECT_NO_THROW(tf2_shm::DirectRingWriter(owner, "base", "wheel"));
}

TEST_F(BridgeTest, SkipsUnframedPosesAndRecoversAfterGraphReplacement)
{
  auto bridge = std::make_shared<GzBridge>(options);
  auto pub = source.Advertise<Poses>(topic);
  Message::ConstSharedPtr received;
  auto sub = observer->create_subscription<Message>(topic, 10,
    [&](Message::ConstSharedPtr msg) {received = std::move(msg);});
  ASSERT_TRUE(until([&] {return pub.HasConnections() && sub->get_publisher_count() == 1;}));
  Poses poses;
  poses.add_pose()->set_name("unframed");
  add_pose(poses, "odom", "base", 1, 0.5);
  ASSERT_TRUE(pub.Publish(poses));
  ASSERT_TRUE(until([&] {return received != nullptr;}));
  ASSERT_EQ(received->transforms.size(), 1u);
  EXPECT_EQ(received->transforms.front().child_frame_id, "base");
  ASSERT_TRUE(reader->canTransform("odom", "base", 1000000123LL));

  graph.reset();
  graph = std::make_unique<tf2_shm::GraphWriter>(owner);
  Poses next;
  add_pose(next, "odom", "base", 2, 1.0);
  ASSERT_TRUE(until([&] {
    pub.Publish(next);
    return reader->canTransform("odom", "base", 2000000123LL);
  }));
}

TEST_F(BridgeTest, RejectsEmptyTopic)
{
  options.append_parameter_override("gz.topic", "");
  EXPECT_THROW(std::make_shared<GzBridge>(options), std::invalid_argument);
}
}  // namespace
