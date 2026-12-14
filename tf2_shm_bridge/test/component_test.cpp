// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include <gtest/gtest.h>

#include "composition_interfaces/srv/load_node.hpp"
#include "composition_interfaces/srv/unload_node.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/component_manager.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "tf2_shm_bridge/writer.hpp"
#include "tf2_shm_core/buffer.hpp"
#include "tf2_shm_core/direct_ring_writer.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{
using namespace std::chrono_literals;
namespace msg = geometry_msgs::msg;
using Load = composition_interfaces::srv::LoadNode;
using Unload = composition_interfaces::srv::UnloadNode;

class BridgeTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    executor->add_node(observer);
    executor->add_node(manager);
  }

  // Runs on the test thread, outside all executor callbacks.
  template<class Service>
  typename Service::Response::SharedPtr call(
    const std::string & service, const typename Service::Request::SharedPtr & request)
  {
    auto client = observer->create_client<Service>("/" + id + "/_container/" + service);
    if (!client->wait_for_service(5s)) {return nullptr;}
    auto response = client->async_send_request(request);
    if (executor->spin_until_future_complete(response, 5s) != rclcpp::FutureReturnCode::SUCCESS) {
      return nullptr;
    }
    return response.get();
  }

  Load::Request::SharedPtr config(const std::string & type)
  {
    auto request = std::make_shared<Load::Request>();
    request->package_name = "tf2_shm_bridge";
    request->plugin_name = "tf2_shm_bridge::" + type + "Bridge";
    request->remap_rules = {"input:=/" + id + "/source", "/clock:=/" + id + "/clock"};
    request->parameters = {rclcpp::Parameter("common.shm_namespace", id).to_parameter_msg()};
    request->extra_arguments = {
      rclcpp::Parameter("use_intra_process_comms", true).to_parameter_msg()};
    return request;
  }

  template<class Message>
  void exercise(const std::string & type, const Message & input,
    bool has_parent, bool has_child, bool simulated = false)
  {
    SCOPED_TRACE(type);
    tf2_shm::WriterOptions owner;
    owner.shm_namespace = id;
    owner.default_capacity = 16;
    owner.max_frames = 16;
    owner.direct_writers["base"] = "world";
    tf2_shm::GraphWriter graph(owner);
    tf2_shm::BufferOptions options;
    options.shm_namespace = id;
    tf2_shm::Buffer reader(options);

    auto request = config(type);
    if (!has_parent) {
      request->parameters.push_back(rclcpp::Parameter("frame_id", "world").to_parameter_msg());
    }
    if (!has_child) {
      request->parameters.push_back(rclcpp::Parameter("child_frame_id", "base").to_parameter_msg());
    }
    if (simulated) {
      request->parameters.push_back(rclcpp::Parameter("use_sim_time", true).to_parameter_msg());
    }
    auto pub = observer->create_publisher<Message>("/" + id + "/source", rclcpp::SensorDataQoS());
    auto loaded = call<Load>("load_node", request);
    ASSERT_TRUE(loaded);
    ASSERT_TRUE(loaded->success) << loaded->error_message;
    ASSERT_EQ(pub->get_intra_process_subscription_count(), 1u);

    const auto before = observer->now().nanoseconds();
    auto clock = observer->create_publisher<rosgraph_msgs::msg::Clock>(
      "/" + id + "/clock", rclcpp::ClockQoS());
    rosgraph_msgs::msg::Clock tick;
    tick.clock.sec = 42;
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    do {
      if (simulated) {clock->publish(tick);}
      executor->spin_some();
      pub->publish(input);
      executor->spin_some();
      const auto sample = reader.lookupTransform("world", "base", 0);
      if (sample && (!simulated || sample.timestamp == 42000000000LL)) {break;}
      std::this_thread::sleep_for(5ms);
    } while (std::chrono::steady_clock::now() < deadline);

    const auto sample = reader.lookupTransform("world", "base", 0);
    ASSERT_TRUE(sample);
    EXPECT_DOUBLE_EQ(sample.pose.translation.x(), 2.5);
    if (has_parent) {
      EXPECT_EQ(sample.timestamp, 4000000321LL);
    } else if (simulated) {
      EXPECT_EQ(sample.timestamp, 42000000000LL);
    } else {
      EXPECT_GE(sample.timestamp, before);
      EXPECT_LE(sample.timestamp, observer->now().nanoseconds());
    }

    auto unload = std::make_shared<Unload::Request>();
    unload->unique_id = loaded->unique_id;
    auto result = call<Unload>("unload_node", unload);
    ASSERT_TRUE(result && result->success);
    EXPECT_EQ(pub->get_intra_process_subscription_count(), 0u);
    EXPECT_NO_THROW(tf2_shm::DirectRingWriter(owner, "world", "base"));
  }

  const std::string id = "bridge_" + std::to_string(tf2_shm::monotonic_now_ns());
  std::shared_ptr<rclcpp::Executor> executor =
    std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  rclcpp::Node::SharedPtr observer = std::make_shared<rclcpp::Node>(
    id + "_source", rclcpp::NodeOptions().use_intra_process_comms(true));
  std::shared_ptr<rclcpp_components::ComponentManager> manager =
    std::make_shared<rclcpp_components::ComponentManager>(executor, id);
};

TEST_F(BridgeTest, StampedInputsKeepTheirMeasurementTime)
{
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "world";
  odom.header.stamp.sec = 4;
  odom.header.stamp.nanosec = 321;
  odom.child_frame_id = "base";
  odom.pose.pose.position.x = 2.5;
  odom.pose.pose.orientation.w = 1;
  exercise("Odometry", odom, true, true);

  msg::PoseStamped stamped;
  stamped.header = odom.header;
  stamped.pose = odom.pose.pose;
  exercise("PoseStamped", stamped, true, false);

  msg::PoseWithCovarianceStamped covariance;
  covariance.header = odom.header;
  covariance.pose = odom.pose;
  exercise("PoseWithCovarianceStamped", covariance, true, false);

  msg::TransformStamped tf;
  tf.header = odom.header;
  tf.child_frame_id = odom.child_frame_id;
  tf.transform.translation.x = 2.5;
  tf.transform.rotation.w = 1;
  exercise("TransformStamped", tf, true, true);
}

TEST_F(BridgeTest, HeaderlessInputsUseNodeClock)
{
  msg::PoseWithCovariance covariance;
  covariance.pose.position.x = 2.5;
  covariance.pose.orientation.w = 1;
  exercise("Pose", covariance.pose, false, false, true);
  exercise("PoseWithCovariance", covariance, false, false);

  msg::Transform tf;
  tf.translation.x = 2.5;
  tf.rotation.w = 1;
  exercise("Transform", tf, false, false);
}

TEST_F(BridgeTest, RejectsMissingRequiredFrameIdsAtLoad)
{
  for (const auto & type : {"Pose", "PoseStamped", "Transform"}) {
    auto result = call<Load>("load_node", config(type));
    ASSERT_TRUE(result);
    EXPECT_FALSE(result->success) << type;
    EXPECT_NE(result->error_message.find("frame_id"), std::string::npos);
  }
}
}  // namespace
