// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "tf2_shm_client/buffer_client.hpp"

#include <gtest/gtest.h>
#include <tf2_shm_interfaces/srv/lookup_transform.hpp>
#include <tf2_shm_interfaces/srv/lookup_transform_full.hpp>
#include <tf2_shm_interfaces/srv/can_transform.hpp>
#include <tf2_shm_interfaces/srv/can_transform_full.hpp>

using namespace std::chrono_literals;
namespace
{
namespace srv = tf2_shm_interfaces::srv;
using Client = tf2_shm_client::BufferClient;
using Status = tf2_shm_interfaces::msg::BufferStatus;

struct ClientTest : testing::Test
{
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>("test_cpp_client");
  rclcpp::executors::SingleThreadedExecutor executor;
  std::vector<rclcpp::ServiceBase::SharedPtr> services;
  tf2_shm_client::ClientOptions options{250ms, nullptr};
  Client client{node, "test_cpp_provider", options};

  void SetUp() override
  {
    executor.add_node(node);
    services.push_back(node->create_service<srv::LookupTransform>("test_cpp_provider/lookup_transform",
        [](srv::LookupTransform::Request::SharedPtr request,
          srv::LookupTransform::Response::SharedPtr response) {
          response->transform.header.stamp = request->time;
          response->transform.child_frame_id = request->source_frame;
          if (request->target_frame == "missing") {response->status.code = Status::LOOKUP_ERROR;}
        }));
    services.push_back(node->create_service<srv::LookupTransformFull>(
        "test_cpp_provider/lookup_transform_full",
        [](srv::LookupTransformFull::Request::SharedPtr req,
          srv::LookupTransformFull::Response::SharedPtr res) {
          res->transform.header.stamp = req->target_time;
          res->transform.header.frame_id = req->fixed_frame;
        }));
    services.push_back(node->create_service<srv::CanTransform>("test_cpp_provider/can_transform",
        [](srv::CanTransform::Request::SharedPtr, srv::CanTransform::Response::SharedPtr response) {
          response->can_transform = true;
        }));
    services.push_back(node->create_service<srv::CanTransformFull>(
        "test_cpp_provider/can_transform_full",
        [](srv::CanTransformFull::Request::SharedPtr, srv::CanTransformFull::Response::SharedPtr res) {
          res->status.code = Status::TIMEOUT;
          res->status.message = "deadline";
        }));
    ASSERT_TRUE(client.waitForServer(3s));
  }
};

TEST_F(ClientTest, AsyncBothSignaturesAndLocalCancellation)
{
  const tf2::TimePoint t(123ns);
  int callbacks = 0;
  auto cancelled = client.waitForTransform("map", "base", t, 1s, [&](const auto &) {++callbacks;});
  client.cancel(cancelled);
  EXPECT_THROW(cancelled.get(), tf2::LookupException);
  auto future = client.waitForTransform("map", t, "base", t, "odom", 1s,
      [&](const auto & f) {++callbacks; EXPECT_EQ(f.get().header.frame_id, "odom");});
  ASSERT_EQ(executor.spin_until_future_complete(future, 2s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(future.get().header.stamp.nanosec, 123U);
  EXPECT_EQ(callbacks, 1);
  auto failed = client.waitForTransform("missing", "base", t, 0ns);
  ASSERT_EQ(executor.spin_until_future_complete(failed, 2s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_THROW(failed.get(), tf2::LookupException);
}

TEST_F(ClientTest, BlockingInterfaceAndProviderDeadline)
{
  EXPECT_THROW(client.lookupTransform("map", "base"), tf2::TimeoutException);
  EXPECT_THROW(client.lookupTransform("map", "base", tf2::TimePointZero, -1ns),
    tf2::InvalidArgumentException);
  auto queries = std::async(std::launch::async, [&] {
      const auto t = tf2::TimePoint(42ns);
      const tf2_ros::BufferInterface & buffer = client;
      EXPECT_EQ(buffer.lookupTransform("map", "base", t, 0ns).child_frame_id, "base");
      EXPECT_EQ(buffer.lookupTransform("map", t, "base", t, "odom", 0ns).header.stamp.nanosec, 42U);
      EXPECT_TRUE(buffer.canTransform("map", "base", t, 0ns));
      std::string error;
      EXPECT_FALSE(buffer.canTransform("map", t, "base", t, "odom", 0ns, &error));
      EXPECT_EQ(error, "deadline");
    });
  while (queries.wait_for(0ns) != std::future_status::ready) {executor.spin_once(10ms);}
  queries.get();
}

TEST_F(ClientTest, AsyncDeadlineWhenProviderDisappears)
{
  int callbacks = 0;
  auto future = client.waitForTransform("map", "base", tf2::TimePointZero, 0ns,
      [&](const auto &) {++callbacks;});
  // The provider was discoverable at send time, but never processes this request.
  services.clear();
  ASSERT_EQ(executor.spin_until_future_complete(future, 2s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_THROW(future.get(), tf2::TimeoutException);
  EXPECT_EQ(callbacks, 1);
}

TEST_F(ClientTest, DestructionSettlesUndeliveredFuture)
{
  auto temporary = std::make_unique<Client>(node.get(), "test_cpp_provider", options);
  ASSERT_TRUE(temporary->waitForServer(3s));
  auto future = temporary->waitForTransform("map", "sensor", tf2::TimePointZero, 1s);
  temporary.reset();
  EXPECT_THROW(future.get(), tf2::LookupException);
}
}  // namespace
