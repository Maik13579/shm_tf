// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <thread>
#include <unistd.h>

#include <gtest/gtest.h>
#include <laser_geometry/laser_geometry.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "shm_tf_core/graph.hpp"
#include "shm_tf_ros/compatible_buffer.hpp"

namespace
{
using namespace std::chrono_literals;

class CompatibleBufferTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    shm_tf::WriterOptions options;
    options.shm_namespace = client.shm_namespace =
      "compatible_" + std::to_string(getpid()) + "_" + std::to_string(shm_tf::monotonic_now_ns());
    options.domain_id = client.domain_id = 0;
    options.max_frames = 16;
    writer = std::make_unique<shm_tf::GraphWriter>(options);
  }

  void insert(int seconds, double x)
  {
    shm_tf::Pose pose;
    pose.translation.x() = x;
    ASSERT_EQ(writer->insert("map", "sensor", seconds * 1000000000LL, pose).status,
      shm_tf::InsertStatus::accepted);
  }

  shm_tf_ros::BufferOptions client;
  std::unique_ptr<shm_tf::GraphWriter> writer;
};

TEST_F(CompatibleBufferTest, ReadsSharedHistoryThroughStockInterfaces)
{
  insert(1, 10);
  insert(3, 30);
  shm_tf_ros::CompatibleBuffer adapter(std::make_shared<rclcpp::Clock>(RCL_ROS_TIME), client);
  tf2_ros::Buffer & stock = adapter;
  tf2::BufferCore & core = stock;
  tf2_ros::BufferInterface & timed = stock;
  const tf2::TimePoint first(1s), middle(2s), last(3s);
  EXPECT_TRUE(core.isUsingDedicatedThread());
  EXPECT_TRUE(core.canTransform("map", "sensor", middle));
  EXPECT_TRUE(timed.canTransform("map", "sensor", middle, 50ms));
  EXPECT_DOUBLE_EQ(core.lookupTransform("map", "sensor", middle).transform.translation.x, 20);
  EXPECT_DOUBLE_EQ(timed.lookupTransform("map", "sensor", middle, 50ms).transform.translation.x, 20);
  EXPECT_TRUE(core.canTransform("sensor", first, "sensor", last, "map"));
  EXPECT_TRUE(timed.canTransform("sensor", first, "sensor", last, "map", 50ms));
  EXPECT_DOUBLE_EQ(core.lookupTransform("sensor", first, "sensor", last, "map")
    .transform.translation.x, 20);
  EXPECT_DOUBLE_EQ(timed.lookupTransform("sensor", first, "sensor", last, "map", 50ms)
    .transform.translation.x, 20);
  EXPECT_TRUE(adapter.canTransform("map", "sensor", rclcpp::Time(2, 0)));
  EXPECT_DOUBLE_EQ(stock.lookupTransform("map", "sensor", rclcpp::Time(2, 0))
    .transform.translation.x, 20);

  geometry_msgs::msg::PointStamped point;
  point.header.frame_id = "sensor";
  point.header.stamp.sec = 2;
  point.point.x = 1;
  EXPECT_DOUBLE_EQ(stock.transform(point, "map", 50ms).point.x, 21);
  EXPECT_EQ(core.getAllFrameNames().size(), 2U);
  core.clear();
  EXPECT_TRUE(core.canTransform("map", "sensor", first));

  // Even a write through the non-virtual stock API must never feed a shared lookup.
  geometry_msgs::msg::TransformStamped local;
  local.header = point.header;
  local.child_frame_id = "local_only";
  local.transform.rotation.w = 1;
  ASSERT_TRUE(core.setTransform(local, "test"));
  std::string error;
  EXPECT_FALSE(stock.canTransform("sensor", "local_only", middle, 1ms, &error));
  EXPECT_FALSE(error.empty());
  EXPECT_THROW(core.lookupTransform("sensor", "local_only", middle), tf2::LookupException);
}

TEST_F(CompatibleBufferTest, LaserGeometryUsesBothScanEndpoints)
{
  insert(1, 10);
  insert(2, 20);
  shm_tf_ros::CompatibleBuffer buffer(std::make_shared<rclcpp::Clock>(RCL_ROS_TIME), client);
  tf2::BufferCore & core = buffer;
  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "sensor";
  scan.header.stamp.sec = 1;
  scan.angle_max = scan.angle_increment = 1.57079633f;
  scan.time_increment = 1.0f;
  scan.range_min = 0.1f;
  scan.range_max = 5.0f;
  scan.ranges = {1.0f, 1.0f};
  sensor_msgs::msg::PointCloud2 cloud;
  laser_geometry::LaserProjection projector;
  projector.transformLaserScanToPointCloud("map", scan, cloud, core);
  ASSERT_EQ(cloud.width, 2U);
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
  EXPECT_NEAR(*x, 11, 1e-5);
  ++x;
  EXPECT_NEAR(*x, 20, 1e-5);
}

TEST_F(CompatibleBufferTest, CustomTimerReceivesIndependentHandoffs)
{
  struct Timer : tf2_ros::CreateTimerInterface
  {
    std::atomic<unsigned> count{};
    std::promise<void> both_scheduled;

    tf2_ros::TimerHandle createTimer(
      rclcpp::Clock::SharedPtr, const tf2::Duration &, tf2_ros::TimerCallbackType) override
    {
      const auto id = ++count;
      if (id == 2) {both_scheduled.set_value();}
      return id;
    }

    void cancel(const tf2_ros::TimerHandle &) override {}
    void reset(const tf2_ros::TimerHandle &) override {}
    void remove(const tf2_ros::TimerHandle &) override {}
  };

  rclcpp::Node node("compatible_custom_timer");
  shm_tf_ros::CompatibleBuffer buffer(node, client);
  auto timer = std::make_shared<Timer>();
  buffer.setCreateTimerInterface(timer);
  insert(1, 1);
  for (int i = 0; i < 2; ++i) {
    buffer.waitForTransform("map", "sensor", tf2::TimePoint(2s), 5s, [](const auto &) {});
  }
  insert(2, 2);
  EXPECT_EQ(timer->both_scheduled.get_future().wait_for(2s), std::future_status::ready);
}

TEST_F(CompatibleBufferTest, DefersToLifecycleCallbackGroupAndCancelsThroughBase)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("compatible_lifecycle");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_callback_group(group, node->get_node_base_interface());
  std::promise<std::thread::id> delivered;
  auto result = delivered.get_future();
  std::shared_ptr<tf2_ros::Buffer> buffer =
    std::make_shared<shm_tf_ros::CompatibleBuffer>(*node, client, group);
  auto future = buffer->waitForTransform("map", "sensor", rclcpp::Time(1, 0),
    rclcpp::Duration::from_seconds(2), [&](const auto &) {
      delivered.set_value(std::this_thread::get_id());
    });
  insert(1, 10);
  ASSERT_EQ(executor.spin_until_future_complete(result, 2s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(result.get(), std::this_thread::get_id());
  EXPECT_DOUBLE_EQ(future.get().transform.translation.x, 10);

  auto cancelled = buffer->waitForTransform("map", "sensor", tf2::TimePoint(2s), 2s, {});
  buffer->cancel(cancelled);
  EXPECT_THROW(cancelled.get(), tf2::LookupException);
  auto pending = buffer->waitForTransform("map", "sensor", tf2::TimePoint(3s), 2s, {});
  buffer.reset();
  ASSERT_EQ(pending.wait_for(1s), std::future_status::ready);
  EXPECT_THROW(pending.get(), tf2::LookupException);
}
}  // namespace
