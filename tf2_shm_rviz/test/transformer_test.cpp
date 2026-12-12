// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Load the installed plugin and exercise RViz lookups and callback lifetime.

#include <algorithm>
#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/utilities.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
#include <rviz_common/transformation/frame_transformer.hpp>
#include <tf2/exceptions.hpp>
#include <unistd.h>

#include "tf2_shm_core/graph.hpp"

namespace
{
using namespace std::chrono_literals;
using rviz_common::transformation::FrameTransformerException;
using Transformer = rviz_common::transformation::FrameTransformer;

class SharedMemoryTransformerTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(SharedMemoryTransformerTest, LoadsAndReadsThroughRvizInterface)
{
  auto abstraction = std::make_shared<rviz_common::ros_integration::RosNodeAbstraction>(
    "tf2_shm_rviz_test");
  auto node = abstraction->get_raw_node();
  tf2_shm::WriterOptions options;
  options.domain_id = node->get_node_base_interface()->get_context()->get_domain_id();
  options.shm_namespace = "rviz_" + std::to_string(getpid()) + "_" +
    std::to_string(tf2_shm::monotonic_now_ns());
  options.shm_prefix = "transformer_test";

  node->declare_parameter("tf2_shm.shm_namespace", options.shm_namespace);
  node->declare_parameter("tf2_shm.shm_prefix", options.shm_prefix);
  pluginlib::ClassLoader<Transformer> loader("rviz_common",
    "rviz_common::transformation::FrameTransformer");
  auto transformer = loader.createSharedInstance("tf2_shm_rviz/Shared Memory TF");
  transformer->initialize(abstraction, node->get_clock());

  const tf2::TimePoint first(1s), second(2s), third(3s);
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "sensor";
  pose.header.stamp.sec = 1;
  pose.pose.position.x = 1;
  pose.pose.orientation.w = 1;

  EXPECT_TRUE(transformer->getAllFrameNames().empty());
  EXPECT_THROW(transformer->transform(pose, "map"), FrameTransformerException);
  EXPECT_THROW(transformer->lookupTransform("map", "sensor", first), FrameTransformerException);
  EXPECT_THROW(transformer->lookupTransform("sensor", second, "sensor", first, "map"),
    FrameTransformerException);

  tf2_shm::GraphWriter writer(options);
  const auto insert = [&](const std::string & frame, tf2::TimePoint time, double x) {
      return writer.insert("map", frame, time.time_since_epoch().count(),
          {Eigen::Quaterniond::Identity(), Eigen::Vector3d(x, 0, 0)}).status;
    };
  ASSERT_EQ(insert("sensor", first, 2), tf2_shm::InsertStatus::accepted);
  ASSERT_EQ(insert("sensor", second, 5), tf2_shm::InsertStatus::accepted);

  auto frames = transformer->getAllFrameNames();
  std::sort(frames.begin(), frames.end());
  EXPECT_EQ(frames, (std::vector<std::string>{"map", "sensor"}));
  EXPECT_EQ(node->count_subscribers("/tf"), 0u);
  EXPECT_EQ(node->count_subscribers("/tf_static"), 0u);

  std::string error;
  EXPECT_FALSE(transformer->frameHasProblems("sensor", error));
  EXPECT_TRUE(transformer->frameHasProblems("missing", error));
  EXPECT_FALSE(error.empty());
  EXPECT_TRUE(transformer->canTransform("map", "sensor", second, &error));
  EXPECT_DOUBLE_EQ(transformer->lookupTransform("map", "sensor", second).transform.translation.x, 5);
  EXPECT_TRUE(transformer->canTransform("sensor", second, "sensor", first, "map", &error));
  EXPECT_DOUBLE_EQ(transformer->lookupTransform("sensor", second, "sensor", first, "map")
    .transform.translation.x, -3);

  const auto transformed = transformer->transform(pose, "map");
  EXPECT_EQ(transformed.header.frame_id, "map");
  EXPECT_DOUBLE_EQ(transformed.pose.position.x, 3);

  transformer->clear();
  EXPECT_TRUE(transformer->canTransform("map", "sensor", first, &error));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::promise<double> delivered;
  auto received = delivered.get_future();
  auto pending = transformer->waitForTransform("map", "sensor", third, 2s,
      [&](const auto & ready) {delivered.set_value(ready.get().transform.translation.x);});
  EXPECT_EQ(pending.wait_for(0ns), std::future_status::timeout);
  ASSERT_EQ(insert("sensor", third, 8), tf2_shm::InsertStatus::accepted);
  ASSERT_EQ(executor.spin_until_future_complete(received, 2s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_DOUBLE_EQ(received.get(), 8);

  auto cancelled = transformer->waitForTransform("map", "missing", third, 5s, {});
  transformer->cancel(cancelled);
  ASSERT_EQ(cancelled.wait_for(1s), std::future_status::ready);
  EXPECT_THROW(cancelled.get(), tf2::LookupException);

  bool callback_after_switch = false;
  auto abandoned = transformer->waitForTransform("map", "missing", third, 5s,
      [&](const auto &) {callback_after_switch = true;});
  transformer.reset();
  ASSERT_EQ(abandoned.wait_for(250ms), std::future_status::ready);
  EXPECT_THROW(abandoned.get(), tf2::LookupException);
  executor.spin_some();
  EXPECT_FALSE(callback_after_switch);

  transformer = loader.createSharedInstance("tf2_shm_rviz/Shared Memory TF");
  transformer->initialize(abstraction, node->get_clock());
  EXPECT_DOUBLE_EQ(transformer->lookupTransform("map", "sensor", third).transform.translation.x, 8);
}
}  // namespace
