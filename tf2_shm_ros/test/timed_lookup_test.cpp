// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Compare timed ROS lookup behavior with controlled TF arrival order.

#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <unistd.h>

#include <gtest/gtest.h>
#include <tf2/exceptions.hpp>
#include <tf2_ros/buffer.hpp>

#include "tf2_shm_ros/buffer.hpp"

namespace
{
using namespace std::chrono_literals;

constexpr auto requested = tf2::TimePoint(10s);
constexpr auto deadline = 100ms;

struct TimedLookup : testing::TestWithParam<bool>
{
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  static tf2_shm::WriterOptions writer_options()
  {
    tf2_shm::WriterOptions options;
    options.domain_id = 0;
    options.shm_namespace = "timed_lookup_" + std::to_string(getpid()) + "_" +
      std::to_string(tf2_shm::monotonic_now_ns());
    options.max_frames = 4;
    return options;
  }

  tf2_shm::WriterOptions options{writer_options()};
  tf2_shm::GraphWriter writer{options};
  tf2_shm_ros::Buffer shared{[this] {
      tf2_shm_ros::BufferOptions client;
      client.domain_id = options.domain_id;
      client.shm_namespace = options.shm_namespace;
      return client;
    }()};
  tf2_ros::Buffer stock{std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME)};

  void SetUp() override
  {
    // The test can supply stock TF2 with data while its lookup thread is blocked.
    stock.setUsingDedicatedThread(true);
    insert(9990ms, 1);
  }

  void insert(tf2::Duration stamp, double x)
  {
    tf2_shm::Pose pose;
    pose.translation.x() = x;
    ASSERT_EQ(writer.insert("map", "sensor", stamp.count(), pose).status,
      tf2_shm::InsertStatus::accepted);

    geometry_msgs::msg::TransformStamped sample;
    sample.header.frame_id = "map";
    sample.child_frame_id = "sensor";
    sample.header.stamp = rclcpp::Time(stamp.count());
    sample.transform.translation.x = x;
    sample.transform.rotation.w = 1;
    ASSERT_TRUE(stock.setTransform(sample, "test"));
  }

  geometry_msgs::msg::TransformStamped lookup(tf2::Duration timeout) const
  {
    const auto & buffer = GetParam() ? static_cast<const tf2_ros::BufferInterface &>(shared) : stock;
    return buffer.lookupTransform("map", "sensor", requested, timeout);
  }

  static void expect_interpolated(const geometry_msgs::msg::TransformStamped & output)
  {
    EXPECT_EQ(output.header.frame_id, "map");
    EXPECT_EQ(output.child_frame_id, "sensor");
    EXPECT_EQ(rclcpp::Time(output.header.stamp).nanoseconds(), requested.time_since_epoch().count());
    EXPECT_DOUBLE_EQ(output.transform.translation.x, 2);
  }
};

TEST_P(TimedLookup, InterpolatesWhenNewSampleArrivesDuringWait)
{
  EXPECT_THROW(lookup(0ms), tf2::ExtrapolationException);

  std::promise<void> starting;
  auto started = starting.get_future();
  auto result = std::async(std::launch::async, [&] {
      starting.set_value();
      return lookup(2s);
    });
  ASSERT_EQ(started.wait_for(2s), std::future_status::ready);
  ASSERT_EQ(result.wait_for(30ms), std::future_status::timeout);
  insert(10010ms, 3);
  ASSERT_EQ(result.wait_for(2s), std::future_status::ready);
  expect_interpolated(result.get());
}

TEST_P(TimedLookup, ExpiresBeforeLateSampleArrives)
{
  const auto started = std::chrono::steady_clock::now();
  if (GetParam()) {
    EXPECT_THROW(lookup(deadline), tf2::TimeoutException);
  } else {
    EXPECT_THROW(lookup(deadline), tf2::ExtrapolationException);
  }
  EXPECT_GE(std::chrono::steady_clock::now() - started, deadline - 10ms);

  insert(10010ms, 3);
  expect_interpolated(lookup(0ms));
}

INSTANTIATE_TEST_SUITE_P(Backends, TimedLookup, testing::Bool(),
  [](const testing::TestParamInfo<bool> & info) {return info.param ? "SharedMemory" : "StockTF2";});
}  // namespace
