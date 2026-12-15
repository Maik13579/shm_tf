// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include <gtest/gtest.h>

#include "composition_interfaces/srv/load_node.hpp"
#include "composition_interfaces/srv/unload_node.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "lifecycle_msgs/srv/change_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp_components/component_manager.hpp"
#include "tf2_shm_core/buffer.hpp"
#include "tf2_shm_core/direct_ring_writer.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace
{
using namespace std::chrono_literals;
using Load = composition_interfaces::srv::LoadNode;
using Unload = composition_interfaces::srv::UnloadNode;
using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
using Odom = nav_msgs::msg::Odometry;

class ComponentTest : public testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // Keep the upstream constructor's temporary TF listener off the domain
    // where other packages test the absence of TF subscriptions.
    rclcpp::InitOptions init;
    init.use_default_domain_id();
    init.set_domain_id((init.get_domain_id() + 2) % 100);
    rclcpp::init(0, nullptr, init);
  }

  static void TearDownTestSuite() {rclcpp::shutdown();}

  template<class Service>
  typename Service::Response::SharedPtr call(
    const std::string & name, const typename Service::Request::SharedPtr & request)
  {
    auto client = observer->create_client<Service>(name);
    if (!client->wait_for_service(5s)) {return nullptr;}
    auto response = client->async_send_request(request);
    if (executor->spin_until_future_complete(response, 5s) != rclcpp::FutureReturnCode::SUCCESS) {
      return nullptr;
    }
    return response.get();
  }

#ifdef TF2_SHM_RL_LIFECYCLE
  void transition(const std::string & node, uint8_t id)
  {
    using Change = lifecycle_msgs::srv::ChangeState;
    auto request = std::make_shared<Change::Request>();
    request->transition.id = id;
    auto response = call<Change>(node + "/change_state", request);
    ASSERT_TRUE(response && response->success);
  }
#endif

  std::shared_ptr<rclcpp::Executor> executor =
    std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  rclcpp::Node::SharedPtr observer = std::make_shared<rclcpp::Node>(
    "adapter_observer", rclcpp::NodeOptions().use_intra_process_comms(true));
};

TEST_F(ComponentTest, LoadProcessAndUnloadBothFilters)
{
  const auto id = "composition_" + std::to_string(tf2_shm::monotonic_now_ns());
  tf2_shm::WriterOptions owner;
  owner.domain_id = observer->get_node_base_interface()->get_context()->get_domain_id();
  owner.shm_namespace = id;
  owner.default_capacity = 16;
  owner.max_frames = 16;
  owner.direct_writers["base_link"] = "odom";
  tf2_shm::GraphWriter graph(owner);
  tf2_shm::BufferOptions options;
  options.domain_id = owner.domain_id;
  options.shm_namespace = id;
  tf2_shm::Buffer reader(options);
  auto manager = std::make_shared<rclcpp_components::ComponentManager>(executor, id);
  executor->add_node(observer);
  executor->add_node(manager);
  const auto services = "/" + id + "/_container/";
  auto input = observer->create_publisher<Pose>("/" + id + "/pose", 10);

  // The default EKF name must work without arguments. The UKF exercises the
  // container's name, namespace, topic remapping and parameter overrides.
  for (const bool ukf : {false, true}) {
    const std::string output = ukf ? "/" + id + "/estimate" : "/odometry/filtered";
    Odom::ConstSharedPtr odom;
    auto sub = observer->create_subscription<Odom>(output, 10,
      [&](Odom::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        EXPECT_TRUE(info.get_rmw_message_info().from_intra_process);
        odom = msg;
      });
    auto request = std::make_shared<Load::Request>();
    request->package_name = "tf2_shm_robot_localization";
    request->plugin_name = request->package_name + (ukf ? "::Ukf" : "::Ekf");
    request->extra_arguments.push_back(
      rclcpp::Parameter("use_intra_process_comms", true).to_parameter_msg());
    std::vector<bool> config(15, false);
    config[0] = true;
    request->parameters = {
      rclcpp::Parameter("common.shm_namespace", id).to_parameter_msg(),
      rclcpp::Parameter("ros.publish_dynamic", false).to_parameter_msg(),
      rclcpp::Parameter("pose0", input->get_topic_name()).to_parameter_msg(),
      rclcpp::Parameter("pose0_config", config).to_parameter_msg()};
    if (ukf) {
      request->node_name = "custom_ukf";
      request->node_namespace = "/" + id;
      request->remap_rules = {"odometry/filtered:=estimate"};
      request->parameters.push_back(rclcpp::Parameter("alpha", 0.1).to_parameter_msg());
    }
    auto loaded = call<Load>(services + "load_node", request);
    ASSERT_TRUE(loaded);
    ASSERT_TRUE(loaded->success) << loaded->error_message;
    EXPECT_EQ(loaded->full_node_name, ukf ? "/" + id + "/custom_ukf" : "/ekf_filter_node");
#ifdef TF2_SHM_RL_LIFECYCLE
    using Transition = lifecycle_msgs::msg::Transition;
    ASSERT_NO_FATAL_FAILURE(transition(loaded->full_node_name, Transition::TRANSITION_CONFIGURE));
    ASSERT_NO_FATAL_FAILURE(transition(loaded->full_node_name, Transition::TRANSITION_ACTIVATE));
#endif
    ASSERT_EQ(input->get_intra_process_subscription_count(), 1u);
    auto pose = std::make_unique<Pose>();
    pose->header.frame_id = "odom";
    pose->header.stamp = observer->now();
    const double x = ukf ? 5.0 : 2.0;
    pose->pose.pose.position.x = x;
    pose->pose.pose.orientation.w = 1.0;
    pose->pose.covariance[0] = 0.1;
    input->publish(std::move(pose));
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!odom && std::chrono::steady_clock::now() < deadline) {
      executor->spin_some();
      std::this_thread::sleep_for(5ms);
    }
    ASSERT_TRUE(odom);
    EXPECT_NEAR(odom->pose.pose.position.x, x, 1e-8);
    const auto tf = reader.lookupTransform("odom", "base_link", 0);
    ASSERT_TRUE(tf);
    EXPECT_NEAR(tf.pose.translation.x(), x, 1e-8);

#ifdef TF2_SHM_RL_LIFECYCLE
    ASSERT_NO_FATAL_FAILURE(transition(loaded->full_node_name, Transition::TRANSITION_DEACTIVATE));
#endif
    auto unload = std::make_shared<Unload::Request>();
    unload->unique_id = loaded->unique_id;
    auto result = call<Unload>(services + "unload_node", unload);
    ASSERT_TRUE(result && result->success);
    EXPECT_EQ(input->get_intra_process_subscription_count(), 0u);
    EXPECT_NO_THROW(tf2_shm::DirectRingWriter(owner, "odom", "base_link"));
  }
}
}  // namespace
