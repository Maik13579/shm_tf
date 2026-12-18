// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include "shm_tf_ros/transform_broadcaster.hpp"

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <unistd.h>

#include <thread>

#include "shm_tf_core/buffer.hpp"

using namespace std::chrono_literals;

namespace
{
using shm_tf_ros::BroadcastMode;
using shm_tf_ros::BroadcasterOptions;
using shm_tf_ros::TransformBroadcaster;
using TFMessage = tf2_msgs::msg::TFMessage;

geometry_msgs::msg::TransformStamped sample(const std::string & parent, const std::string & child,
  std::uint32_t stamp = 10)
{
  geometry_msgs::msg::TransformStamped pose;
  pose.header.frame_id = parent;
  pose.child_frame_id = child;
  pose.header.stamp.nanosec = stamp;
  pose.transform.translation.x = 3.0;
  pose.transform.rotation.w = 1.0;
  return pose;
}

class BroadcasterTest : public testing::TestWithParam<BroadcastMode>
{
protected:
  void SetUp() override {context->init(0, nullptr);}
  void TearDown() override {context->shutdown("test finished");}

  std::shared_ptr<rclcpp::Node> make_node() const
  {
    rclcpp::NodeOptions options;
    options.context(context).arguments({"--ros-args", "-r", "/tf:=" + topic});
    return std::make_shared<rclcpp::Node>("shm_broadcaster", options);
  }

  shm_tf::WriterOptions owner_options() const
  {
    shm_tf::WriterOptions options;
    options.shm_namespace = name;
    options.domain_id = context->get_domain_id();
    options.direct_writers = {{"odom", "map"}};
    return options;
  }

  const std::string name = "broadcaster_" + std::to_string(getpid()) + "_" +
    std::to_string(shm_tf::monotonic_now_ns());
  const std::string topic = "/" + name + "/tf";
  const std::shared_ptr<rclcpp::Context> context = std::make_shared<rclcpp::Context>();
};
}  // namespace

TEST_P(BroadcasterTest, WritesConfiguredEdgesAndMirrorsTheOriginalBatch)
{
  auto node = make_node();
  auto config = owner_options();
  shm_tf::GraphWriter owner(config);
  shm_tf::BufferOptions reader_options;
  reader_options.domain_id = config.domain_id;
  reader_options.shm_namespace = config.shm_namespace;
  shm_tf::Buffer reader(reader_options);

  BroadcasterOptions options;
  options.shm_namespace = config.shm_namespace;
  options.mode = GetParam();
  TransformBroadcaster broadcaster(node, options);
  TFMessage::ConstSharedPtr received;
  auto subscriber = node->create_subscription<TFMessage>(topic, 20,
      [&](TFMessage::ConstSharedPtr message) {received = std::move(message);});
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(node);
  const auto delegated = sample("map", "odom");
  if (options.mode == BroadcastMode::shm_only) {
    EXPECT_EQ(node->count_publishers(topic), 0U);
    broadcaster.sendTransform(delegated);
    EXPECT_THROW(broadcaster.sendTransform(sample("odom", "ordinary")), std::runtime_error);
    const auto results = broadcaster.sendTransformBatch({sample("odom", "ordinary"), delegated});
    ASSERT_EQ(results.size(), 2U);
    EXPECT_FALSE(results[0].status);
    EXPECT_FALSE(results[0].error.empty());
    EXPECT_EQ(results[1].status, shm_tf::InsertStatus::duplicate);
    EXPECT_TRUE(results[1].error.empty());
  } else {
    auto deadline = std::chrono::steady_clock::now() + 2s;
    while (!subscriber->get_publisher_count() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(2ms);
    }
    ASSERT_EQ(subscriber->get_publisher_count(), 1U);
    const std::vector transforms{delegated, sample("odom", "ordinary")};
    const auto results = broadcaster.sendTransformBatch(transforms);
    ASSERT_EQ(results.size(), 2U);
    EXPECT_EQ(results[0].status, shm_tf::InsertStatus::accepted);
    EXPECT_TRUE(results[0].error.empty());
    EXPECT_FALSE(results[1].status);
    EXPECT_TRUE(results[1].error.empty());
    deadline = std::chrono::steady_clock::now() + 2s;
    while (!received && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(2ms);
    }
    ASSERT_TRUE(received);
    EXPECT_EQ(received->transforms, transforms);
  }
  const auto result = reader.lookupTransform("map", "odom", 10);
  ASSERT_EQ(result.status, shm_tf::Status::ok);
  EXPECT_DOUBLE_EQ(result.pose.translation.x(), 3.0);
  EXPECT_EQ(reader.lookupTransform("odom", "ordinary", 10).status, shm_tf::Status::unknown_frame);
}

INSTANTIATE_TEST_SUITE_P(Modes, BroadcasterTest, testing::Values(
    BroadcastMode::shm_only, BroadcastMode::shm_then_tf, BroadcastMode::tf_then_shm));

TEST_F(BroadcasterTest, SupportsTf2NodeInterfaceConstructors)
{
  auto node = make_node();
  BroadcasterOptions options;
  options.shm_namespace = name;
  options.mode = BroadcastMode::shm_only;
  TransformBroadcaster interfaces(node->get_node_parameters_interface(),
    node->get_node_topics_interface(), rclcpp::QoS(10), rclcpp::PublisherOptions(), options);
#if __has_include("rclcpp/node_interfaces/node_interfaces.hpp")
  TransformBroadcaster::RequiredInterfaces required(*node);
  TransformBroadcaster grouped(required, options);
#endif
  EXPECT_EQ(node->count_publishers(topic), 0U);
}
