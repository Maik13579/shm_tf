// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Exercise listener startup overrides using the Jazzy parameter parser.

#include <gtest/gtest.h>
#include <unistd.h>

#include "tf2_shm_core/buffer.hpp"
#include "tf2_shm_core/direct_ring_writer.hpp"
#include "tf2_shm_ros/listener.hpp"

namespace
{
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
  const tf2_shm::BufferOptions reader_options = [] {
      tf2_shm::BufferOptions result;
      result.shm_namespace = "listener_config_" + std::to_string(getpid()) + "_" +
        std::to_string(tf2_shm::monotonic_now_ns());
      return result;
    }();
};

TEST_F(ListenerConfig, DeclaresReadOnlyCapacityLeavesFromYaml)
{
  auto config = options();
  config.arguments({"--ros-args", "--params-file", TF2_SHM_LISTENER_CONFIG});
  config.append_parameter_override("buffer.preallocate_configured", true);
  tf2_shm_ros::Listener listener(config);

  constexpr auto name = "buffer.capacities.robot/laser";
  ASSERT_TRUE(listener.has_parameter(name));
  EXPECT_EQ(listener.get_parameter(name).as_int(), 512);
  EXPECT_TRUE(listener.describe_parameter(name).read_only);
  EXPECT_FALSE(listener.set_parameter(rclcpp::Parameter(name, 128)).successful);
  EXPECT_EQ(listener.get_parameter("buffer.max_shm_bytes").as_int(), 0);
  EXPECT_TRUE(listener.describe_parameter("buffer.max_shm_bytes").read_only);

  auto reader_config = reader_options;
  reader_config.domain_id = context->get_domain_id();
  tf2_shm::Buffer reader(reader_config);
  EXPECT_TRUE(reader.getFrameId("robot/laser"));
  EXPECT_TRUE(reader.getFrameId("odom"));
}

TEST_F(ListenerConfig, RejectsInvalidCapacity)
{
  auto config = options();
  config.append_parameter_override("buffer.capacities.robot/laser", 31);
  EXPECT_THROW(tf2_shm_ros::Listener{config}, std::invalid_argument);
}

TEST_F(ListenerConfig, AcceptsLegacyList)
{
  auto config = options();
  config.append_parameter_override("buffer.capacities", std::vector<std::string>{"odom=256"});
  tf2_shm_ros::Listener listener(config);
  EXPECT_TRUE(listener.describe_parameter("buffer.capacities").read_only);
  auto reader_config = reader_options;
  reader_config.domain_id = context->get_domain_id();
  tf2_shm::Buffer reader(reader_config);
  EXPECT_FALSE(reader.getFrameId("odom"));
}

TEST_F(ListenerConfig, RejectsInvalidSharedMemoryBudget)
{
  for (const auto cap : {-1, 1}) {
    auto config = options();
    config.append_parameter_override("buffer.max_shm_bytes", cap);
    EXPECT_THROW(tf2_shm_ros::Listener{config}, std::invalid_argument);
  }
}

TEST_F(ListenerConfig, PublishesFixedDirectEdgeAtStartup)
{
  auto config = options();
  config.append_parameter_override("buffer.direct_writers.robot/odom", std::string("map"));
  config.append_parameter_override("buffer.capacities.robot/odom", 8);
  tf2_shm_ros::Listener listener(config);

  auto native = reader_options;
  native.domain_id = context->get_domain_id();
  tf2_shm::Buffer reader(native);
  EXPECT_TRUE(listener.describe_parameter("buffer.direct_writers.robot/odom").read_only);
  EXPECT_EQ(reader.lookupTransform("map", "robot/odom", 0).status, tf2_shm::Status::empty);
  tf2_shm::DirectRingWriter writer(native, "map", "robot/odom");
  EXPECT_EQ(writer.insert(1, {}), tf2_shm::InsertStatus::accepted);
  EXPECT_EQ(reader.lookupTransform("map", "robot/odom", 0).status, tf2_shm::Status::ok);
}
}  // namespace
