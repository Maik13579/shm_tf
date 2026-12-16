// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Exercise listener startup overrides using the Jazzy parameter parser.

#include <gtest/gtest.h>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/qos.hpp>
#include <unistd.h>

#include <thread>

#include "shm_tf_core/buffer.hpp"
#include "shm_tf_core/direct_ring_writer.hpp"
#include "shm_tf_core/transform_writer.hpp"
#include "shm_tf_ros/listener.hpp"
#include "shm_tf_model/model.hpp"

namespace
{
using namespace std::chrono_literals;

class ListenerConfig : public testing::Test
{
protected:
  void SetUp() override {context->init(0, nullptr);}

  rclcpp::NodeOptions options() const
  {
    rclcpp::NodeOptions config;
    config.context(context).parameter_overrides({
      rclcpp::Parameter("common.shm_namespace", reader_options.shm_namespace),
      rclcpp::Parameter("diagnostics.enabled", false),
    });
    return config;
  }

  void TearDown() override {context->shutdown("test finished");}

  const rclcpp::Context::SharedPtr context = std::make_shared<rclcpp::Context>();
  const shm_tf::BufferOptions reader_options = [] {
      shm_tf::BufferOptions result;
      result.shm_namespace = "listener_config_" + std::to_string(getpid()) + "_" +
        std::to_string(shm_tf::monotonic_now_ns());
      return result;
    }();
};

TEST_F(ListenerConfig, DeclaresReadOnlyCapacityLeavesFromYaml)
{
  auto config = options();
  config.arguments({"--ros-args", "--params-file", SHM_TF_LISTENER_CONFIG});
  config.append_parameter_override("buffer.preallocate_configured", true);
  shm_tf_ros::Listener listener(config);

  constexpr auto name = "buffer.capacities.robot/laser";
  ASSERT_TRUE(listener.has_parameter(name));
  EXPECT_EQ(listener.get_parameter(name).as_int(), 512);
  EXPECT_TRUE(listener.describe_parameter(name).read_only);
  EXPECT_FALSE(listener.set_parameter(rclcpp::Parameter(name, 128)).successful);
  EXPECT_EQ(listener.get_parameter("buffer.max_shm_bytes").as_int(), 0);
  EXPECT_TRUE(listener.describe_parameter("buffer.max_shm_bytes").read_only);

  auto reader_config = reader_options;
  reader_config.domain_id = context->get_domain_id();
  shm_tf::Buffer reader(reader_config);
  EXPECT_TRUE(reader.getFrameId("robot/laser"));
  EXPECT_TRUE(reader.getFrameId("odom"));
}

TEST_F(ListenerConfig, RejectsInvalidCapacity)
{
  auto config = options();
  config.append_parameter_override("buffer.capacities.robot/laser", 31);
  EXPECT_THROW(shm_tf_ros::Listener{config}, std::invalid_argument);
}

TEST_F(ListenerConfig, AcceptsLegacyList)
{
  auto config = options();
  config.append_parameter_override("buffer.capacities", std::vector<std::string>{"odom=256"});
  shm_tf_ros::Listener listener(config);
  EXPECT_TRUE(listener.describe_parameter("buffer.capacities").read_only);
  auto reader_config = reader_options;
  reader_config.domain_id = context->get_domain_id();
  shm_tf::Buffer reader(reader_config);
  EXPECT_FALSE(reader.getFrameId("odom"));
}

TEST_F(ListenerConfig, RejectsInvalidSharedMemoryBudget)
{
  for (const auto cap : {-1, 1}) {
    auto config = options();
    config.append_parameter_override("buffer.max_shm_bytes", cap);
    EXPECT_THROW(shm_tf_ros::Listener{config}, std::invalid_argument);
  }
}

TEST_F(ListenerConfig, ReceivesPreviouslyUnknownChildrenFromNativeQueue)
{
  auto config = options();
  config.append_parameter_override("buffer.transform_writers.camera.child_prefixes",
    std::vector<std::string>{"tag_"});
  config.append_parameter_override("buffer.transform_writers.camera.ring_capacity", 16);
  config.append_parameter_override("buffer.transform_writers.camera.max_children", 2);
  shm_tf_ros::Listener listener(config);
  EXPECT_TRUE(listener.describe_parameter("buffer.transform_writers.camera.child_prefixes").read_only);
  auto native = reader_options;
  native.domain_id = context->get_domain_id();
  shm_tf::Buffer reader(native);
  shm_tf::TransformWriter writer(native, "camera");
  ASSERT_EQ(writer.try_enqueue("lidar", "tag_42", 1, {}), shm_tf::EnqueueStatus::queued);
  ASSERT_EQ(reader.lookupTransform("lidar", "tag_42", 1, std::chrono::seconds(1)).status,
    shm_tf::Status::ok);
  shm_tf::Buffer::FrameHistory h;
  ASSERT_EQ(reader.frameHistory("tag_42", h), shm_tf::Status::ok);
  EXPECT_EQ(h.frame.capacity, 16U);
}

TEST_F(ListenerConfig, RejectsInvalidQueueDeclarations)
{
  for (const auto & field : {"max_child", "queue_capacity"}) {
    auto config = options();
    config.append_parameter_override(std::string("buffer.transform_writers.camera.") + field, 8);
    EXPECT_THROW(shm_tf_ros::Listener{config}, std::invalid_argument);
  }
}

TEST_F(ListenerConfig, PublishesFixedDirectEdgeAtStartup)
{
  auto config = options();
  config.append_parameter_override("buffer.direct_writers.robot/odom", std::string("map"));
  config.append_parameter_override("buffer.capacities.robot/odom", 8);
  shm_tf_ros::Listener listener(config);

  auto native = reader_options;
  native.domain_id = context->get_domain_id();
  shm_tf::Buffer reader(native);
  EXPECT_TRUE(listener.describe_parameter("buffer.direct_writers.robot/odom").read_only);
  EXPECT_EQ(reader.lookupTransform("map", "robot/odom", 0).status, shm_tf::Status::empty);
  shm_tf::DirectRingWriter writer(native, "map", "robot/odom");
  EXPECT_EQ(writer.insert(1, {}), shm_tf::InsertStatus::accepted);
  EXPECT_EQ(reader.lookupTransform("map", "robot/odom", 0).status, shm_tf::Status::ok);
}

TEST_F(ListenerConfig, LoadsOrderedModelFilesBeforeSubscriptions)
{
  const std::string dir = SHM_TF_LISTENER_MODELS;
  auto config = options();
  config.append_parameter_override("model.files",
    std::vector<std::string>{dir + "mount.yml", dir + "sensor.json", dir + "patch.yaml"});
  config.append_parameter_override("model.frame_prefix", "r/");
  config.append_parameter_override("buffer.transform_writers.camera.child_prefixes",
    std::vector<std::string>{"r/optical"});
  if (!shm_tf::Model::supports("yaml") || !shm_tf::Model::supports("json")) {
    EXPECT_THROW(shm_tf_ros::Listener{config}, std::invalid_argument);
    return;
  }
  auto native = reader_options;
  native.domain_id = context->get_domain_id();
  shm_tf::Buffer reader(native);
  {
    shm_tf_ros::Listener listener(config);
    EXPECT_TRUE(listener.describe_parameter("model.files").read_only);
    auto pose = reader.lookupTransform("r/base", "r/sensor", 123);
    ASSERT_EQ(pose.status, shm_tf::Status::ok);
    EXPECT_NEAR(pose.pose.translation.x(), 1, 1e-10);
    EXPECT_NEAR(pose.pose.translation.y(), 2.5, 1e-10);
    EXPECT_FALSE(reader.getFrameId("base"));
    // A native producer can extend the loaded model without owning its frames.
    shm_tf::TransformWriter camera(native, "camera");
    ASSERT_EQ(camera.try_enqueue_static("r/sensor", "r/optical", {}),
      shm_tf::EnqueueStatus::queued);
    const auto optical = reader.lookupTransform("r/base", "r/optical", 9999, 1s);
    ASSERT_EQ(optical.status, shm_tf::Status::ok);
    EXPECT_NEAR(optical.pose.translation.y(), 2.5, 1e-10);
  }
  config.append_parameter_override("buffer.direct_writers.r/sensor", "r/mount");
  EXPECT_THROW(shm_tf_ros::Listener{config}, std::invalid_argument);
}

TEST_F(ListenerConfig, AcceptsExpandedRobotDescription)
{
  auto config = options();
  config.append_parameter_override("robot_description", std::string(
      R"(<robot name="test"><link name="base"/><link name="tool"/>)"
      R"(<joint name="j" type="fixed"><parent link="base"/><child link="tool"/></joint></robot>)"));
  if (!shm_tf::Model::supports("urdf")) {
    EXPECT_THROW(shm_tf_ros::Listener{config}, std::invalid_argument);
    return;
  }
  shm_tf_ros::Listener listener(config);
  auto native = reader_options;
  native.domain_id = context->get_domain_id();
  shm_tf::Buffer reader(native);
  EXPECT_EQ(reader.lookupTransform("base", "tool", 123).status, shm_tf::Status::ok);
}

TEST_F(ListenerConfig, CommitsOneRevisionPerTfMessage)
{
  using TfMessage = tf2_msgs::msg::TFMessage;
  const auto dynamic_topic = "/" + reader_options.shm_namespace + "/tf";
  const auto static_topic = "/" + reader_options.shm_namespace + "/tf_static";
  auto config = options();
  config.append_parameter_override("common.tf_topic", dynamic_topic);
  config.append_parameter_override("common.tf_static_topic", static_topic);
  config.append_parameter_override("buffer.transform_writers.camera.child_prefixes",
    std::vector<std::string>{"tag_"});
  auto listener = std::make_shared<shm_tf_ros::Listener>(config);
  auto dynamic_pub = listener->create_publisher<TfMessage>(dynamic_topic, tf2_ros::DynamicBroadcasterQoS());
  auto static_pub = listener->create_publisher<TfMessage>(static_topic, tf2_ros::StaticBroadcasterQoS());
  auto reader_config = reader_options;
  reader_config.domain_id = context->get_domain_id();
  shm_tf::Buffer reader(reader_config);
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(listener);

  const auto until = [&](auto ready) {
      const auto deadline = std::chrono::steady_clock::now() + 2s;
      while (!ready() && std::chrono::steady_clock::now() < deadline) {
        executor.spin_some();
        std::this_thread::sleep_for(1ms);
      }
      return ready();
    };
  ASSERT_TRUE(until([&] {return dynamic_pub->get_subscription_count() && static_pub->get_subscription_count();}));

  const auto sample = [](const char * parent, const char * child) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.frame_id = parent;
      tf.child_frame_id = child;
      tf.header.stamp.nanosec = 10;
      tf.transform.rotation.w = 1;
      tf.transform.translation.x = 1;
      return tf;
    };
  shm_tf::Buffer::GraphVersion initial, statics, dynamics;
  ASSERT_EQ(reader.waitForGraphChange({}, initial), shm_tf::Status::ok);
  TfMessage message;
  message.transforms = {
    sample("map", "mount"), sample("mount", "sensor"), sample("mount", "tag_static")};
  static_pub->publish(message);
  ASSERT_TRUE(until([&] {return reader.waitForGraphChange(initial, statics) == shm_tf::Status::ok;}));
  EXPECT_EQ(statics.revision, initial.revision + 2);
  message.transforms = {sample("map", "odom"), sample("", "invalid"), sample("odom", "base"),
    sample("odom", "tag_42")};
  dynamic_pub->publish(message);
  ASSERT_TRUE(until([&] {return reader.waitForGraphChange(statics, dynamics) == shm_tf::Status::ok;}));
  EXPECT_EQ(dynamics.revision, statics.revision + 2);
  EXPECT_DOUBLE_EQ(reader.lookupTransform("map", "sensor", 10).pose.translation.x(), 2);
  EXPECT_DOUBLE_EQ(reader.lookupTransform("map", "base", 10).pose.translation.x(), 2);
  EXPECT_FALSE(reader.getFrameId("invalid"));
  EXPECT_FALSE(reader.getFrameId("tag_static"));
  EXPECT_FALSE(reader.getFrameId("tag_42"));

  // The skipped DDS sample must not compete with the native producer at the same stamp.
  shm_tf::TransformWriter writer(reader_config, "camera");
  ASSERT_EQ(writer.try_enqueue("sensor", "tag_42", 10, {}), shm_tf::EnqueueStatus::queued);
  EXPECT_EQ(reader.lookupTransform("sensor", "tag_42", 10, 1s).status, shm_tf::Status::ok);
}
}  // namespace
