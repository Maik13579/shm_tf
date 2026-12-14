// SPDX-License-Identifier: Apache-2.0

#include "../src/robot_state_publisher.hpp"

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "tf2_shm_core/buffer.hpp"
#include "tf2_shm_ros/listener.hpp"

#include <chrono>
#include <fstream>
#include <iterator>
#include <thread>
#include <vector>

#include <unistd.h>

namespace
{
using namespace std::chrono_literals;
using tf2_shm_robot_state_publisher::RobotStatePublisher;
using TFMessage = tf2_msgs::msg::TFMessage;
constexpr auto first_stamp = 1000000000;
constexpr auto second_stamp = 2000000000;

std::string load_test_urdf()
{
  std::ifstream input(TEST_URDF);
  return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

class RobotStatePublisherTest : public testing::Test
{
protected:
  void SetUp() override {context->init(0, nullptr);}
  void TearDown() override {context->shutdown("test finished");}

  rclcpp::NodeOptions options() const
  {
    return rclcpp::NodeOptions().context(context).arguments(
      {"--ros-args", "-r", "__ns:=/" + name, "-r", "/tf:=tf", "-r", "/tf_static:=tf_static"});
  }

  std::shared_ptr<tf2_shm_ros::Listener> listener() const
  {
    auto params = options();
    params.append_parameter_override("common.shm_namespace", name);
    params.append_parameter_override("diagnostics.enabled", false);
    params.append_parameter_override("buffer.direct_writers.test/arm", "test/base");
    params.append_parameter_override("buffer.direct_writers.test/finger", "test/arm");
    params.append_parameter_override("buffer.direct_writers.test/mirror", "test/arm");
    params.append_parameter_override("buffer.direct_writers.test/tip", "test/mirror");
    params.append_parameter_override("buffer.direct_writers.test/wrist_yaw", "test/arm");
    params.append_parameter_override("buffer.direct_writers.test/wrist_pitch", "test/wrist_yaw");
    params.append_parameter_override("buffer.direct_writers.test/wrist_roll", "test/wrist_pitch");
    params.append_parameter_override("buffer.direct_writers.test/counterweight", "test/wrist_pitch");
    return std::make_shared<tf2_shm_ros::Listener>(params);
  }

  std::shared_ptr<RobotStatePublisher> publisher(bool mirror, bool description_topic = false) const
  {
    auto params = options();
    if (description_topic) {
      params.append_parameter_override("use_robot_description_topic", true);
    } else {
      params.append_parameter_override("robot_description", load_test_urdf());
    }
    params.append_parameter_override("frame_prefix", "test/");
    params.append_parameter_override("common.shm_namespace", name);
    params.append_parameter_override("ros.publish_dynamic", mirror);
    return std::make_shared<RobotStatePublisher>(params);
  }

  tf2_shm::Buffer reader() const
  {
    tf2_shm::BufferOptions config;
    config.domain_id = context->get_domain_id();
    config.shm_namespace = name;
    return tf2_shm::Buffer(config);
  }

  rclcpp::ExecutorOptions executor_options() const
  {
    rclcpp::ExecutorOptions result;
    result.context = context;
    return result;
  }

  const std::string name = "robot_state_test_" + std::to_string(getpid()) + "_" +
    std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  const std::shared_ptr<rclcpp::Context> context = std::make_shared<rclcpp::Context>();
};

template<typename Predicate>
bool spin_until(rclcpp::Executor & executor, Predicate predicate)
{
  const auto deadline = std::chrono::steady_clock::now() + 4s;
  while (!predicate() && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(2ms);
  }
  return predicate();
}

sensor_msgs::msg::JointState joints(std::string name, double position, std::int32_t seconds)
{
  sensor_msgs::msg::JointState msg;
  msg.header.stamp.sec = seconds;
  msg.name.push_back(std::move(name));
  msg.position.push_back(position);
  return msg;
}
}  // namespace

TEST_F(RobotStatePublisherTest, PublishesDynamicSamplesToShmWithoutDynamicRosPublisher)
{
  auto owner = listener();
  auto robot = publisher(false);
  auto buffer = reader();
  auto driver = std::make_shared<rclcpp::Node>("test_driver", options());
  auto joint_pub = driver->create_publisher<sensor_msgs::msg::JointState>(
      "joint_states", rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor executor(executor_options());
  executor.add_node(owner);
  executor.add_node(robot);
  ASSERT_TRUE(spin_until(executor, [&] {return joint_pub->get_subscription_count() == 1;}));

  EXPECT_EQ(driver->count_publishers("tf"), 0U);
  joint_pub->publish(joints("slide", 0.6, 1));
  ASSERT_TRUE(spin_until(executor, [&] {
    return buffer.canTransform("test/base", "test/arm", first_stamp);
  }));
  EXPECT_NEAR(buffer.lookupTransform("test/base", "test/arm", first_stamp).pose.translation.x(),
      0.6, 1e-12);
  ASSERT_TRUE(spin_until(executor, [&] {
    return buffer.canTransform("test/base", "test/sensor", first_stamp);
  }));
  EXPECT_DOUBLE_EQ(
    buffer.lookupTransform("test/base", "test/sensor", first_stamp).pose.translation.y(), 0.5);

  joint_pub->publish(joints("slide", 0.8, 2));
  ASSERT_TRUE(spin_until(executor, [&] {
    return buffer.canTransform("test/base", "test/arm", second_stamp);
  }));
  EXPECT_NEAR(buffer.lookupTransform("test/base", "test/arm", second_stamp).pose.translation.x(),
      0.8, 1e-12);
}

TEST_F(RobotStatePublisherTest, BatchesPartialUpdatesWithOriginalTimestampsAndMimicPositions)
{
  auto owner = listener();
  auto robot = publisher(true);
  auto buffer = reader();
  auto client = std::make_shared<rclcpp::Node>("test_client", options());
  auto joint_pub = client->create_publisher<sensor_msgs::msg::JointState>(
      "joint_states", rclcpp::SensorDataQoS());
  std::vector<TFMessage> received;
  auto tf_sub = client->create_subscription<TFMessage>("tf", rclcpp::QoS(10),
      [&](const TFMessage & msg) {received.push_back(msg);});

  rclcpp::executors::SingleThreadedExecutor executor(executor_options());
  executor.add_node(owner);
  executor.add_node(robot);
  executor.add_node(client);
  ASSERT_TRUE(spin_until(executor, [&] {
    return tf_sub->get_publisher_count() == 1 && joint_pub->get_subscription_count() == 1;
  }));
  joint_pub->publish(joints("slide", 0.6, 1));
  joint_pub->publish(joints("grip", 0.3, 2));
  ASSERT_TRUE(spin_until(executor, [&] {
    return buffer.canTransform("test/base", "test/arm", first_stamp) &&
           buffer.canTransform("test/mirror", "test/tip", second_stamp);
  }));
  EXPECT_NEAR(
    buffer.lookupTransform("test/arm", "test/mirror", second_stamp).pose.translation.y(),
    -0.2, 1e-12);
  EXPECT_NEAR(buffer.lookupTransform("test/mirror", "test/tip", second_stamp).pose.translation.z(),
    -0.4, 1e-12);

  ASSERT_TRUE(spin_until(executor, [&] {return received.size() >= 2;}));
  ASSERT_EQ(received.size(), 2U);
  ASSERT_EQ(received[0].transforms.size(), 1U);
  EXPECT_EQ(received[0].transforms.front().child_frame_id, "test/arm");
  EXPECT_EQ(received[0].transforms.front().header.stamp.sec, 1);
  ASSERT_EQ(received[1].transforms.size(), 3U);
  for (const auto & transform : received[1].transforms) {
    EXPECT_EQ(transform.header.stamp.sec, 2);
    EXPECT_EQ(transform.header.stamp.nanosec, 0U);
  }
}

TEST_F(RobotStatePublisherTest, ComposesThreeAxisWristAndUpdatesRotationalMimic)
{
  auto owner = listener();
  auto robot = publisher(false);
  auto buffer = reader();
  auto driver = std::make_shared<rclcpp::Node>("test_driver", options());
  auto joint_pub = driver->create_publisher<sensor_msgs::msg::JointState>(
      "joint_states", rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor executor(executor_options());
  executor.add_node(owner);
  executor.add_node(robot);
  ASSERT_TRUE(spin_until(executor, [&] {return joint_pub->get_subscription_count() == 1;}));

  constexpr double slide = 0.45;
  constexpr double yaw = 6.9;
  constexpr double pitch = -0.42;
  constexpr double roll = 0.57;
  constexpr auto stamp = first_stamp + 250000000;
  sensor_msgs::msg::JointState update;
  update.header.stamp.sec = 1;
  update.header.stamp.nanosec = 250000000;
  update.name = {"wrist_roll_joint", "free_joint", "slide", "wrist_yaw_joint", "wrist_pitch_joint"};
  update.position = {roll, 1.0, slide, yaw, pitch};
  update.velocity = {0.1, 0.2, 0.3, 0.4, 0.5};
  update.effort = {1.0, 2.0, 3.0, 4.0, 5.0};
  joint_pub->publish(update);

  ASSERT_TRUE(spin_until(executor, [&] {
    return buffer.canTransform("test/base", "test/tool_tcp", stamp) &&
           buffer.canTransform("test/wrist_pitch", "test/counterweight", stamp);
  }));
  using Eigen::AngleAxisd;
  using Eigen::Vector3d;
  const Eigen::Quaterniond wrist_rotation =
    AngleAxisd(yaw, Vector3d::UnitZ()) * AngleAxisd(pitch, Vector3d::UnitY()) *
    AngleAxisd(roll, Vector3d::UnitX());
  const Eigen::Quaterniond tool_offset =
    AngleAxisd(0.34, Vector3d::UnitZ()) * AngleAxisd(-0.20, Vector3d::UnitY()) *
    AngleAxisd(0.12, Vector3d::UnitX());
  const auto tool = buffer.lookupTransform("test/base", "test/tool_tcp", stamp);
  EXPECT_EQ(tool.timestamp, stamp);
  EXPECT_TRUE(tool.pose.translation.isApprox(
    Vector3d(slide + 0.15, -0.04, 0.20) + wrist_rotation * Vector3d(0.11, 0.02, -0.03), 1e-12));
  EXPECT_NEAR(tool.pose.rotation.angularDistance(wrist_rotation * tool_offset), 0.0, 1e-12);

  const auto counterweight =
    buffer.lookupTransform("test/wrist_pitch", "test/counterweight", stamp);
  const Eigen::Quaterniond derived =
    AngleAxisd(0.2, Vector3d::UnitY()) * AngleAxisd(-0.5 * roll + 0.15, Vector3d::UnitX());
  EXPECT_TRUE(counterweight.pose.translation.isApprox(Vector3d(-0.03, 0.065, 0.04), 1e-12));
  EXPECT_NEAR(counterweight.pose.rotation.angularDistance(derived), 0.0, 1e-12);
  EXPECT_EQ(buffer.lookupTransform("test/base", "test/floating_platform", stamp).status,
    tf2_shm::Status::unknown_frame);

  auto explicit_update = joints("wrist_roll_joint", 0.8, 2);
  explicit_update.name.push_back("counterweight_joint");
  explicit_update.position.push_back(0.23);
  joint_pub->publish(explicit_update);
  ASSERT_TRUE(spin_until(executor, [&] {
    return buffer.canTransform("test/wrist_pitch", "test/counterweight", second_stamp);
  }));
  const Eigen::Quaterniond explicit_rotation =
    AngleAxisd(0.2, Vector3d::UnitY()) * AngleAxisd(0.23, Vector3d::UnitX());
  const auto explicit_value =
    buffer.lookupTransform("test/wrist_pitch", "test/counterweight", second_stamp);
  EXPECT_NEAR(explicit_value.pose.rotation.angularDistance(explicit_rotation), 0.0, 1e-12);
}

TEST_F(RobotStatePublisherTest, AppliesRollingTimestampGateToDirectRingsAndRos)
{
  auto owner = listener();
  auto robot = publisher(true);
  auto buffer = reader();
  auto client = std::make_shared<rclcpp::Node>("test_client", options());
  auto joint_pub = client->create_publisher<sensor_msgs::msg::JointState>(
      "joint_states", rclcpp::SensorDataQoS());
  std::vector<tf2_shm::Timestamp> arm_ros_stamps;
  auto tf_sub = client->create_subscription<TFMessage>("tf", rclcpp::QoS(10),
      [&](const TFMessage & msg) {
        for (const auto & transform : msg.transforms) {
          if (transform.child_frame_id == "test/arm") {
            arm_ros_stamps.push_back(rclcpp::Time(transform.header.stamp).nanoseconds());
          }
        }
      });
  rclcpp::executors::SingleThreadedExecutor executor(executor_options());
  executor.add_node(owner);
  executor.add_node(robot);
  executor.add_node(client);
  ASSERT_TRUE(spin_until(executor, [&] {
    return tf_sub->get_publisher_count() == 1 && joint_pub->get_subscription_count() == 1;
  }));
  EXPECT_FALSE(robot->set_parameter(rclcpp::Parameter("publish_frequency", 0.0)).successful);

  joint_pub->publish(joints("slide", 0.45, 1));
  ASSERT_TRUE(spin_until(executor, [&] {return arm_ros_stamps.size() == 1;}));
  EXPECT_EQ(buffer.lookupTransform("test/base", "test/arm", 0).timestamp, first_stamp);

  constexpr std::uint32_t interval_ns = 10000000;
  constexpr tf2_shm::Timestamp fast_stamp = first_stamp + interval_ns;
  auto fast = joints("slide", 0.6, 1);
  fast.header.stamp.nanosec = interval_ns;
  joint_pub->publish(fast);
  auto other = joints("grip", 0.25, 1);
  other.header.stamp.nanosec = interval_ns;
  joint_pub->publish(other);
  ASSERT_TRUE(spin_until(executor, [&] {
    return buffer.canTransform("test/arm", "test/finger", fast_stamp);
  }));
  EXPECT_EQ(buffer.lookupTransform("test/base", "test/arm", 0).timestamp, first_stamp);
  EXPECT_EQ(arm_ros_stamps.size(), 1U);

  ASSERT_TRUE(robot->set_parameter(rclcpp::Parameter("ignore_timestamp", true)).successful);
  ASSERT_TRUE(spin_until(executor, [&] {
    if (buffer.canTransform("test/base", "test/arm", fast_stamp) && arm_ros_stamps.size() >= 2) {
      return true;
    }
    if (!buffer.canTransform("test/base", "test/arm", fast_stamp)) {
      joint_pub->publish(fast);
    }
    return false;
  }));
  EXPECT_EQ(arm_ros_stamps[1], fast_stamp);
  EXPECT_NEAR(buffer.lookupTransform("test/base", "test/arm", fast_stamp).pose.translation.x(),
    0.6, 1e-12);
}

TEST_F(RobotStatePublisherTest, ReloadsDescriptionFromTopic)
{
  auto owner = listener();
  auto robot = publisher(false, true);
  auto buffer = reader();
  auto client = std::make_shared<rclcpp::Node>("test_client", options());
  auto description_pub = client->create_publisher<std_msgs::msg::String>(
      "robot_description", rclcpp::QoS(1).transient_local());
  rclcpp::executors::SingleThreadedExecutor executor(executor_options());
  executor.add_node(owner);
  executor.add_node(robot);
  ASSERT_TRUE(spin_until(executor, [&] {return description_pub->get_subscription_count() == 1;}));
  EXPECT_EQ(client->count_publishers("robot_description"), 1U);
  EXPECT_FALSE(buffer.canTransform("test/base", "test/sensor", first_stamp));

  std_msgs::msg::String description;
  description.data = load_test_urdf();
  description_pub->publish(description);
  ASSERT_TRUE(spin_until(executor, [&] {
    return buffer.canTransform("test/base", "test/sensor", first_stamp);
  }));
  EXPECT_DOUBLE_EQ(
    buffer.lookupTransform("test/base", "test/sensor", first_stamp).pose.translation.y(), 0.5);

  const std::string old_origin = "xyz=\"0 0.5 0\"";
  const auto origin = description.data.find(old_origin);
  ASSERT_NE(origin, std::string::npos);
  description.data.replace(origin, old_origin.size(), "xyz=\"0 0.75 0\"");
  description_pub->publish(description);
  ASSERT_TRUE(spin_until(executor, [&] {
    const auto sensor = buffer.lookupTransform("test/base", "test/sensor", first_stamp);
    return sensor && sensor.pose.translation.y() == 0.75;
  }));
}
