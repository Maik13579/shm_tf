// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Exercise stock TF2 overloads with the shim injected at runtime.

#include <chrono>
#include <iostream>
#include <memory>
#include <thread>
#include <type_traits>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <rcl/time.h>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/create_timer_ros.hpp>
#include <tf2_ros/message_filter.hpp>

namespace
{
using namespace std::chrono_literals;

template<typename Timer = tf2_ros::CreateTimerROS>
tf2_ros::CreateTimerInterface::SharedPtr make_timer(rclcpp::Node & node)
{
  auto base = node.get_node_base_interface();
  auto timers = node.get_node_timers_interface();
  if constexpr (std::is_constructible_v<Timer, decltype(base), decltype(timers)>) {
    return std::make_shared<Timer>(std::move(base), std::move(timers));
  } else {
    return std::make_shared<Timer>(typename Timer::RequiredInterfaces{base, timers});
  }
}

// Newer TF2 builds take grouped node interfaces at this constructor argument.
template<typename Filter>
auto message_filter_node(const rclcpp::Node::SharedPtr & node, int)
-> typename Filter::RequiredInterfaces
{
  return typename Filter::RequiredInterfaces{*node};
}

template<typename Filter>
const rclcpp::Node::SharedPtr & message_filter_node(const rclcpp::Node::SharedPtr & node, long)
{
  return node;
}

void expect_cancelled(const tf2_ros::TransformStampedFuture & future)
{
  if (future.wait_for(0ns) != std::future_status::ready) {
    throw std::runtime_error("cancelled future was left pending");
  }
  try {future.get();} catch (const tf2::LookupException &) {return;}
  throw std::runtime_error("expected a cancelled future");
}

void test_async(tf2_ros::Buffer & buffer)
{
  auto node = std::make_shared<rclcpp::Node>("tf2_shm_preload_test");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto timer = make_timer(*node);
  buffer.setCreateTimerInterface(timer);
  tf2_ros::AsyncBufferInterface & async = buffer;
  unsigned callbacks = 0;
  auto slow = async.waitForTransform("world", "sensor", tf2::TimePoint(5s), 2s,
      [&](const auto &) {++callbacks;});
  auto fast = buffer.waitForTransform("world", "sensor2", tf2::TimePoint(4s), 2s,
      [&](const auto &) {++callbacks;});
  std::cout << "async waiting for sensor2" << std::endl;
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (fast.wait_for(0ns) != std::future_status::ready &&
    std::chrono::steady_clock::now() < deadline)
  {
    executor.spin_once(10ms);
  }
  if (fast.wait_for(0ns) != std::future_status::ready ||
    fast.get().transform.translation.x != 44 ||
    slow.wait_for(0ns) != std::future_status::timeout || callbacks != 1)
  {
    throw std::runtime_error("async requests did not complete independently on the executor");
  }
  async.cancel(slow);
  expect_cancelled(slow);
  auto retired = std::make_unique<tf2_ros::Buffer>(std::make_shared<rclcpp::Clock>());
  retired->setCreateTimerInterface(timer);
  auto pending = retired->waitForTransform("world", "sensor", tf2::TimePoint(6s), 2s,
      [&](const auto &) {++callbacks;});
  retired.reset();
  expect_cancelled(pending);
  executor.spin_some();
  if (callbacks != 1) {throw std::runtime_error("a retired request delivered its callback");}

  auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  if (rcl_enable_ros_time_override(clock->get_clock_handle()) != RCL_RET_OK ||
    rcl_set_ros_time_override(clock->get_clock_handle(), 10'000'000'000) != RCL_RET_OK)
  {
    throw std::runtime_error("failed to set simulation clock");
  }
  tf2_ros::Buffer simulated(clock);
  simulated.setCreateTimerInterface(timer);
  auto timeout = simulated.waitForTransform("world", "sensor", tf2::TimePoint(8s), 30ms,
      [&](const auto &) {++callbacks;});
  std::this_thread::sleep_for(70ms);
  executor.spin_some();
  if (timeout.wait_for(0ns) != std::future_status::timeout ||
    rcl_set_ros_time_override(clock->get_clock_handle(), 10'100'000'000) != RCL_RET_OK)
  {
    throw std::runtime_error("timeout fired during paused simulation or clock advance failed");
  }
  const auto timeout_deadline = std::chrono::steady_clock::now() + 1s;
  while (timeout.wait_for(0ns) != std::future_status::ready &&
    std::chrono::steady_clock::now() < timeout_deadline)
  {
    executor.spin_once(10ms);
  }
  if (timeout.wait_for(0ns) != std::future_status::ready || callbacks != 2) {
    throw std::runtime_error("ROS-time timeout did not complete");
  }
  try {timeout.get();} catch (const tf2::TimeoutException &) {return;}
  throw std::runtime_error("expected a ROS-time timeout exception");
}

void test_message_filter(tf2_ros::Buffer & buffer)
{
  using Point = geometry_msgs::msg::PointStamped;
  using Filter = tf2_ros::MessageFilter<Point>;
  auto node = std::make_shared<rclcpp::Node>("tf2_shm_preload_filter_test");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  buffer.setCreateTimerInterface(make_timer(*node));

  // RViz filters maps in their own frame before localization registers that frame.
  {
    bool map_delivered = false;
    Filter map_filter(buffer, "unregistered_map", 4, message_filter_node<Filter>(node, 0), 2s);
    map_filter.registerCallback([&](const Point::ConstSharedPtr &) {map_delivered = true;});
    auto point = std::make_shared<Point>();
    point->header.frame_id = "unregistered_map";
    point->header.stamp.sec = 1;
    map_filter.add(point);
    if (!map_delivered) {throw std::runtime_error("identity filter waited for frame registration");}
  }

  unsigned delivered = 0;
  unsigned retired_callbacks = 0;
  Filter filter(buffer, "world", 4, message_filter_node<Filter>(node, 0), 2s);
  filter.registerCallback([&](const Point::ConstSharedPtr & point) {
      if (point->header.stamp.sec != static_cast<int>(5 + delivered)) {
        throw std::runtime_error("message filter delivered an unexpected timestamp");
      }
      ++delivered;
    });

  for (int second = 5; second <= 6; ++second) {
    auto point = std::make_shared<Point>();
    point->header.frame_id = "sensor";
    point->header.stamp.sec = second;
    if (second == 6) {
      // Queue the same sample on a short-lived filter. Its destruction must
      // cancel the wait before a later publication can invoke its callback.
      Filter retired(buffer, "world", 4, message_filter_node<Filter>(node, 0), 2s);
      retired.registerCallback([&](const Point::ConstSharedPtr &) {++retired_callbacks;});
      retired.add(point);
    }
    const auto previous = delivered;
    filter.add(point);
    if (delivered != previous) {throw std::runtime_error("filter did not wait for TF");}
    std::cout << "message filter waiting for timestamp " << second << std::endl;
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (delivered == previous && std::chrono::steady_clock::now() < deadline) {
      executor.spin_once(10ms);
    }
    executor.spin_some();
    if (delivered != previous + 1 || retired_callbacks != 0) {
      throw std::runtime_error("message filter delivery or teardown failed");
    }
  }
}

void test_intra_process()
{
  auto node = std::make_shared<rclcpp::Node>("tf2_shm_preload_ipc_test",
      rclcpp::NodeOptions().use_intra_process_comms(true));
  const auto publisher = node->create_publisher<tf2_msgs::msg::TFMessage>("/tf", 10);
  const auto subscription = node->create_subscription<tf2_msgs::msg::TFMessage>("/tf", 10,
      [](tf2_msgs::msg::TFMessage::ConstSharedPtr) {});
  if (std::string(publisher->get_topic_name()) != "/tf" ||
    std::string(subscription->get_topic_name()) != "/_disabled/tf" ||
    publisher->get_intra_process_subscription_count() != 0)
  {
    throw std::runtime_error("TF publication or intra-process subscription used the wrong topic");
  }
}

void test_listener_restart(tf2_ros::Buffer & buffer)
{
  auto node = std::make_shared<rclcpp::Node>("tf2_shm_preload_restart_test");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  buffer.setCreateTimerInterface(make_timer(*node));

  std::cout << "waiting for listener shutdown" << std::endl;
  const auto stopped_deadline = std::chrono::steady_clock::now() + 3s;
  while (buffer.canTransform("world", "sensor", tf2::TimePoint(6s), 0ns)) {
    if (std::chrono::steady_clock::now() >= stopped_deadline) {
      throw std::runtime_error("preloaded buffer kept serving data after listener shutdown");
    }
    executor.spin_once(10ms);
  }

  // Keep the stock Buffer and its async owner alive across listener replacement.
  auto future = buffer.waitForTransform("world", "sensor", tf2::TimePoint(1s), 4s, {});
  if (future.wait_for(0ns) != std::future_status::timeout) {
    throw std::runtime_error("restart wait finished before the new listener started");
  }
  std::cout << "waiting for listener restart" << std::endl;
  const auto deadline = std::chrono::steady_clock::now() + 4s;
  while (future.wait_for(0ns) != std::future_status::ready &&
    std::chrono::steady_clock::now() < deadline)
  {
    executor.spin_once(10ms);
  }
  if (future.wait_for(0ns) != std::future_status::ready ||
    future.get().transform.translation.x != 101)
  {
    throw std::runtime_error("restart wait did not receive data from the new listener");
  }
}
}  // namespace

int main()
{
  using namespace std::chrono_literals;
  const tf2::TimePoint first(1s), second(2s), third(3s);
  const auto timeout = tf2::Duration(2s);
  const rclcpp::Duration ros_timeout = rclcpp::Duration::from_seconds(2);
  const rclcpp::Time ros_first(1, 0), ros_second(2, 0);

  tf2_ros::Buffer buffer(std::make_shared<rclcpp::Clock>());
  const tf2::BufferCore & core = buffer;
  if (!core.canTransform("world", "sensor", second) ||
    core.lookupTransform("world", "sensor", second).transform.translation.x != 24 ||
    !core.canTransform("sensor", second, "sensor", first, "world") ||
    core.lookupTransform("sensor", second, "sensor", first, "world").transform.translation.x != -10 ||
    !buffer.canTransform("sensor", second, "sensor", first, "world", timeout) ||
    buffer.lookupTransform("sensor", second, "sensor", first, "world", timeout)
    .transform.translation.x != -10 ||
    !buffer.canTransform("world", "sensor", ros_second, ros_timeout) ||
    buffer.lookupTransform("world", "sensor", ros_second, ros_timeout).transform.translation.x != 24 ||
    !buffer.canTransform("sensor", ros_second, "sensor", ros_first, "world", ros_timeout) ||
    buffer.lookupTransform("sensor", ros_second, "sensor", ros_first, "world", ros_timeout)
    .transform.translation.x != -10)
  {
    std::cerr << "A stock TF2 lookup did not return the expected shared transform\n";
    return 1;
  }

  if (core.canTransform("world", "sensor", third)) {
    std::cerr << "The future transform was available before the wait\n";
    return 1;
  }
  std::cout << "waiting for timestamp 3" << std::endl;
  if (buffer.lookupTransform("world", "sensor", third, timeout).transform.translation.x != 34 ||
    !buffer.canTransform("world", "sensor", third, timeout))
  {
    std::cerr << "The timed lookup did not return the expected shared transform\n";
    return 1;
  }
  rclcpp::init(0, nullptr);
  test_async(buffer);
  test_message_filter(buffer);
  test_intra_process();
  test_listener_restart(buffer);
  rclcpp::shutdown();
  return 0;
}
