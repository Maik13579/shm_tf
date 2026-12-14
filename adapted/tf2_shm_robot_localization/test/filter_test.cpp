// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include <gtest/gtest.h>

#include "filter.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_shm_core/buffer.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace
{
using namespace std::chrono_literals;
using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
using Transform = geometry_msgs::msg::TransformStamped;
using Odom = nav_msgs::msg::Odometry;
using TF = tf2_msgs::msg::TFMessage;

// Only the reference filter receives a local TF tree. The adapted filter must
// get both the sensor offset and the global filter's odometry from the graph.
template<class T>
class Reference : public robot_localization::RosFilter<T>
{
public:
  using robot_localization::RosFilter<T>::RosFilter;

  void set_transform(
    const std::string & parent, const std::string & child, double x, tf2_shm::Timestamp stamp)
  {
    Transform tf;
    tf.header.frame_id = parent;
    tf.header.stamp = rclcpp::Time(stamp);
    tf.child_frame_id = child;
    tf.transform.translation.x = x;
    tf.transform.rotation.w = 1.0;
    ASSERT_TRUE(this->tf_buffer_->setTransform(tf, "test", stamp == 0));
  }
};

template<class T, class Node>
void start(const std::shared_ptr<Node> & node)
{
  if constexpr (std::is_same_v<T, robot_localization::Ukf>) {
    node->getFilter().setConstants(0.001, 0.0, 2.0);
  }
#ifdef TF2_SHM_RL_LIFECYCLE
  ASSERT_EQ(node->configure().label(), "inactive");
  ASSERT_EQ(node->activate().label(), "active");
#else
  node->initialize();
#endif
}

struct Output
{
  Odom::SharedPtr odom;
  TF::SharedPtr tf;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub;
  rclcpp::Subscription<TF>::SharedPtr tf_sub;

  Output(rclcpp::Node & node, const std::string & ns)
  {
    odom_sub = node.create_subscription<Odom>(ns + "/odometry/filtered", 10,
      [this](Odom::SharedPtr msg) {odom = msg;});
    tf_sub = node.create_subscription<TF>(ns + "/tf", 10,
      [this](TF::SharedPtr msg) {tf = msg;});
  }
};

template<class T>
class FilterTest : public testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // The upstream listener subscribes to global /tf and /tf_static. Isolate
    // those subscriptions from concurrent tests that inspect the ROS graph.
    rclcpp::InitOptions init;
    init.use_default_domain_id();
    init.set_domain_id((init.get_domain_id() + 1) % 100);
    rclcpp::init(0, nullptr, init);
  }

  static void TearDownTestSuite() {rclcpp::shutdown();}

  const std::string id = "rl_" + std::to_string(tf2_shm::monotonic_now_ns());
  const std::string topic = "/" + id + "/pose";
  const std::string ref_ns = "/" + id + "/reference";
  const std::string shm_ns = "/" + id + "/adapted";

  rclcpp::NodeOptions options(const std::string & ns, const std::string & world)
  {
    rclcpp::NodeOptions opts;
    opts.arguments({"test_filter", "--ros-args", "-r", "__ns:=" + ns, "-r", "/tf:=" + ns + "/tf"});
    opts.append_parameter_override("world_frame", world);
    opts.append_parameter_override("pose0", topic);
    std::vector<bool> config(15, false);
    config[0] = config[1] = config[5] = true;
    opts.append_parameter_override("pose0_config", config);
    opts.append_parameter_override("sensor_timeout", 60.0);
    opts.append_parameter_override("transform_time_offset", 0.125);
    opts.append_parameter_override("frequency", 50.0);
    return opts;
  }

  template<class Predicate>
  bool until(Predicate ready)
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      if (ready()) {return true;}
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }

  enum class Scenario {local, global, unreserved, busy, disabled};

  void compare(Scenario scenario)
  {
    const bool global = scenario == Scenario::global;
    const bool mirror = !global;
    const bool publish = scenario != Scenario::disabled;
    const bool reserve = scenario != Scenario::unreserved;
    const std::string world = global ? "map" : "odom";
    const std::string child = global ? "odom" : "base_link";
    auto observer = std::make_shared<rclcpp::Node>("observer_" + id);
    tf2_shm::WriterOptions owner;
    owner.domain_id = observer->get_node_base_interface()->get_context()->get_domain_id();
    owner.shm_namespace = id;
    owner.default_capacity = 16;
    owner.max_frames = 16;
    if (reserve) {owner.direct_writers[child] = world;}
    tf2_shm::GraphWriter graph(owner);
    std::unique_ptr<tf2_shm::DirectRingWriter> existing_writer;
    if (scenario == Scenario::busy) {
      existing_writer = std::make_unique<tf2_shm::DirectRingWriter>(owner, world, child);
    }
    tf2_shm::BufferOptions reader_options;
    reader_options.domain_id = owner.domain_id;
    reader_options.shm_namespace = id;
    tf2_shm::Buffer reader(reader_options);
    Output stock(*observer, ref_ns);
    Output actual(*observer, shm_ns);
    auto input = observer->create_publisher<Pose>(topic, 10);
    auto reference = std::make_shared<Reference<T>>(options(ref_ns, world));
    auto config = options(shm_ns, world);
    config.append_parameter_override("common.shm_namespace", id);
    config.append_parameter_override("ros.publish_dynamic", mirror);
    config.append_parameter_override("publish_tf", publish);
    using Adapted = tf2_shm_robot_localization::Filter<T>;
    auto adapted = std::make_shared<Adapted>(config);
    ASSERT_NO_FATAL_FAILURE(start<T>(reference));
    ASSERT_NO_FATAL_FAILURE(start<T>(adapted));

    const auto add = [&](const std::string & parent, const std::string & frame,
        double x, tf2_shm::Timestamp stamp) {
        tf2_shm::Pose pose;
        pose.translation.x() = x;
        ASSERT_EQ(graph.insert(parent, frame, stamp, pose, stamp == 0).status,
          tf2_shm::InsertStatus::accepted);
        reference->set_transform(parent, frame, x, stamp);
      };
    add(world, "pose_origin", 2.0, 0);
    // Interpolate at the measurement stamp. Older filters use the latest sample.
    constexpr int64_t second = 1000000000;
    const auto stamp = observer->now().nanoseconds() / second * second;
    if (global) {
      add("odom", "base_link", 0.5, stamp - second);
      add("odom", "base_link", 1.5, stamp + second);
    }

    executor.add_node(observer);
    executor.add_node(reference->get_node_base_interface());
    executor.add_node(adapted->get_node_base_interface());
    ASSERT_TRUE(until([&] {
        return input->get_subscription_count() == 2 &&
               stock.odom_sub->get_publisher_count() && actual.odom_sub->get_publisher_count() &&
               stock.tf_sub->get_publisher_count() &&
               (!mirror || !publish || actual.tf_sub->get_publisher_count());
      }));

    Pose measurement;
    measurement.header.frame_id = "pose_origin";
    measurement.header.stamp = rclcpp::Time(stamp);
    measurement.pose.pose.position.x = 4;
    measurement.pose.pose.orientation.z = std::sin(0.25);
    measurement.pose.pose.orientation.w = std::cos(0.25);
    measurement.pose.covariance[0] = 0.2;
    measurement.pose.covariance[7] = 0.2;
    measurement.pose.covariance[35] = 0.1;
    input->publish(measurement);
    ASSERT_TRUE(until([&] {
        return stock.odom && actual.odom && stock.tf && (!mirror || !publish || actual.tf);
      }));
    EXPECT_EQ(*stock.odom, *actual.odom);
    EXPECT_NEAR(actual.odom->pose.pose.position.x, 6.0, 1e-8);
    ASSERT_EQ(stock.tf->transforms.size(), 1u);
    const auto & expected = stock.tf->transforms.front();
    EXPECT_EQ(expected.header.frame_id, world);
    EXPECT_EQ(expected.child_frame_id, child);
    EXPECT_EQ(rclcpp::Time(expected.header.stamp).nanoseconds(),
      rclcpp::Time(measurement.header.stamp).nanoseconds() + 125000000);
    if (mirror && publish) {
      EXPECT_EQ(*actual.tf, *stock.tf);
    } else {
      EXPECT_FALSE(actual.tf);
    }

    const auto sample = reader.lookupTransform(world, child, 0);
    if (reserve && publish && !existing_writer) {
      ASSERT_EQ(sample.status, tf2_shm::Status::ok);
      EXPECT_EQ(sample.timestamp, rclcpp::Time(expected.header.stamp).nanoseconds());
      const auto & p = expected.transform.translation;
      const auto & q = expected.transform.rotation;
      EXPECT_TRUE(sample.pose.translation.isApprox(Eigen::Vector3d(p.x, p.y, p.z)));
      EXPECT_TRUE(sample.pose.rotation.isApprox(Eigen::Quaterniond(q.w, q.x, q.y, q.z)));
    } else {
      EXPECT_FALSE(sample);
    }
    adapted->reset();
    EXPECT_TRUE(reader.lookupTransform(world, "pose_origin", 0));
#ifdef TF2_SHM_RL_LIFECYCLE
    ASSERT_EQ(adapted->deactivate().label(), "inactive");
    ASSERT_EQ(reference->deactivate().label(), "inactive");
#else
    executor.remove_node(adapted->get_node_base_interface());
    adapted.reset();
#endif
    if (existing_writer) {
      EXPECT_EQ(existing_writer->insert(stamp, tf2_shm::Pose{}), tf2_shm::InsertStatus::accepted);
      existing_writer.reset();
    }
    if (reserve) {
      EXPECT_NO_THROW(tf2_shm::DirectRingWriter(owner, world, child));
    }
  }

  rclcpp::executors::SingleThreadedExecutor executor;
};

using EkfTest = FilterTest<robot_localization::Ekf>;
using UkfTest = FilterTest<robot_localization::Ukf>;

TEST_F(EkfTest, LocalFilterMatchesStockAndMirrorsTf) {compare(Scenario::local);}
TEST_F(UkfTest, LocalFilterMatchesStockAndMirrorsTf) {compare(Scenario::local);}
TEST_F(EkfTest, GlobalFilterComposesMapToOdomWithoutRosTf) {compare(Scenario::global);}
TEST_F(UkfTest, GlobalFilterComposesMapToOdomWithoutRosTf) {compare(Scenario::global);}
TEST_F(EkfTest, MissingReservationKeepsRosOutput) {compare(Scenario::unreserved);}
TEST_F(UkfTest, MissingReservationKeepsRosOutput) {compare(Scenario::unreserved);}
TEST_F(EkfTest, BusyRingPreservesOwnerAndRosOutput) {compare(Scenario::busy);}
TEST_F(UkfTest, BusyRingPreservesOwnerAndRosOutput) {compare(Scenario::busy);}
TEST_F(EkfTest, DisabledTfLeavesReservedRingEmpty) {compare(Scenario::disabled);}
TEST_F(UkfTest, DisabledTfLeavesReservedRingEmpty) {compare(Scenario::disabled);}
}  // namespace
