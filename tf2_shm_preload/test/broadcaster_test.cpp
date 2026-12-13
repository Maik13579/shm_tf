// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <unistd.h>

#include <cstdlib>
#include <thread>

#include "tf2_shm_core/buffer.hpp"

using namespace std::chrono_literals;

namespace
{
using Transform = geometry_msgs::msg::TransformStamped;
using Message = tf2_msgs::msg::TFMessage;

Transform sample(const char * parent, const char * child, unsigned time)
{
  Transform transform;
  transform.header.frame_id = parent;
  transform.child_frame_id = child;
  transform.header.stamp.nanosec = time;
  transform.transform.translation.x = static_cast<double>(time);
  transform.transform.rotation.w = 1.0;
  return transform;
}

template<typename Predicate>
bool until(Predicate predicate, rclcpp::executors::SingleThreadedExecutor & executor)
{
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!predicate() && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(2ms);
  }
  return predicate();
}

class PreloadedBroadcaster : public testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    ASSERT_EQ(setenv("TF2_SHM_NAMESPACE", name.c_str(), 1), 0);
  }

  void TearDown() override {rclcpp::shutdown();}

  const std::string name = "broadcaster_preload_" + std::to_string(getpid()) + "_" +
    std::to_string(tf2_shm::monotonic_now_ns());
};
}  // namespace

TEST_F(PreloadedBroadcaster, UsesStockPublisherAndSelectsExactEdges)
{
  const auto * configured_mode = std::getenv("TF2_SHM_BROADCAST_TEST_MODE");
  ASSERT_NE(configured_mode, nullptr);
  const std::string test_mode = configured_mode;
  const bool intercept = test_mode != "unmatched_caller" && test_mode != "no_edges" &&
    test_mode != "bad_config";
  const bool shm_only = test_mode == "shm_only";
  const auto topic = "/" + name + "/tf";
  const auto static_topic = "/" + name + "/tf_static";
  rclcpp::NodeOptions node_options;
  node_options.arguments({"--ros-args", "-r", "/tf:=" + topic, "-r", "/tf_static:=" + static_topic});
  auto node = std::make_shared<rclcpp::Node>("test_broadcaster", node_options);
  auto sink = std::make_shared<rclcpp::Node>("test_subscriber");

  tf2_shm::WriterOptions options;
  options.shm_namespace = name;
  options.direct_writers = {{"odom", "map"}, {"base_footprint", "odom"}};
  options.liveness_lease = 10s;
  auto owner = std::make_unique<tf2_shm::GraphWriter>(options);
  tf2_shm::BufferOptions reader_options;
  reader_options.shm_namespace = name;
  tf2_shm::Buffer reader(reader_options);

  std::vector<Message> received, static_received;
  auto subscription = sink->create_subscription<Message>(topic, 20,
      [&](const Message & message) {received.push_back(message);});
  auto static_subscription = sink->create_subscription<Message>(
    static_topic, tf2_ros::StaticListenerQoS(),
    [&](const Message & message) {static_received.push_back(message);});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(sink);
  tf2_ros::TransformBroadcaster stock(*node);
  tf2_ros::StaticTransformBroadcaster stock_static(*node);
  ASSERT_TRUE(until([&] {
      return subscription->get_publisher_count() && static_subscription->get_publisher_count();
    }, executor));

  const auto delegated = sample("map", "odom", 10);
  stock.sendTransform(delegated);
  const auto base = sample("odom", "base_footprint", 10);
  const auto ordinary = sample("base_footprint", "sensor", 10);
  const auto other_parent = sample("other_map", "odom", 11);
  const std::vector<Transform> mixed{base, ordinary, other_parent};
  stock.sendTransform(mixed);
  const auto static_edge = sample("map", "odom", 99);
  stock_static.sendTransform(static_edge);
  ASSERT_TRUE(until([&] {return !static_received.empty() && received.size() >= (shm_only ? 1U : 2U);},
    executor));
  ASSERT_EQ(static_received[0].transforms, std::vector{static_edge});
  if (shm_only) {
    ASSERT_EQ(received.size(), 1U);
    EXPECT_EQ(received[0].transforms, (std::vector{ordinary, other_parent}));
  } else {
    ASSERT_EQ(received.size(), 2U);
    EXPECT_EQ(received[0].transforms, std::vector{delegated});
    EXPECT_EQ(received[1].transforms, mixed);
  }
  const auto result = reader.lookupTransform("map", "base_footprint", 10);
  if (intercept) {
    ASSERT_EQ(result.status, tf2_shm::Status::ok);
    EXPECT_DOUBLE_EQ(result.pose.translation.x(), 20.0);
    EXPECT_EQ(reader.lookupTransform("map", "odom", 0).timestamp, 10);
    owner.reset();
    owner = std::make_unique<tf2_shm::GraphWriter>(options);
    stock.sendTransform(sample("map", "odom", 2));
    const auto fresh = reader.lookupTransform("map", "odom", 0);
    ASSERT_EQ(fresh.status, tf2_shm::Status::ok);
    EXPECT_EQ(fresh.timestamp, 2);
  } else {
    EXPECT_EQ(result.status, tf2_shm::Status::empty);
  }
}
