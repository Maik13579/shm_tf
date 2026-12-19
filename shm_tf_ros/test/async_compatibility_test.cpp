// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Exercise native-backed TF2 futures and MessageFilter integration.

#include <gtest/gtest.h>
#include <algorithm>
#include <future>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_ros/message_filter.hpp>
#include <unistd.h>

#include "shm_tf_core/async_waiter.hpp"
#include "shm_tf_ros/buffer.hpp"
#include "shm_tf_ros/compatible_buffer.hpp"

using namespace std::chrono_literals;
using shm_tf::Timestamp;

namespace
{
// Newer MessageFilter constructors take grouped interfaces from the node object.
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

struct Namespace
{
  shm_tf::WriterOptions writer;
  shm_tf_ros::BufferOptions client;

  explicit Namespace(std::uint64_t domain = 0)
  {
    writer.domain_id = client.domain_id = domain;
    writer.shm_namespace = client.shm_namespace =
      "async_" + std::to_string(getpid()) + "_" + std::to_string(shm_tf::monotonic_now_ns());
    writer.max_frames = 16;
  }
};

tf2::TimePoint stamp(Timestamp time)
{
  return tf2::TimePoint(std::chrono::nanoseconds(time));
}

void insert(shm_tf::GraphWriter & writer, Timestamp time, double x)
{
  shm_tf::Pose pose;
  pose.translation.x() = x;
  ASSERT_EQ(writer.insert("map", "sensor", time, pose).status, shm_tf::InsertStatus::accepted);
}

// Hold the executor handoff so teardown can be tested at each callback stage.
struct DeferredTimer : tf2_ros::CreateTimerInterface
{
  static constexpr tf2_ros::TimerHandle id = 1;
  std::promise<tf2_ros::TimerCallbackType> scheduled;
  std::shared_future<void> finish_creation;
  std::atomic<bool> removed{false};

  tf2_ros::TimerHandle createTimer(
    rclcpp::Clock::SharedPtr, const tf2::Duration &, tf2_ros::TimerCallbackType callback) override
  {
    scheduled.set_value(std::move(callback));
    if (finish_creation.valid()) {finish_creation.wait();}
    return id;
  }

  void cancel(const tf2_ros::TimerHandle &) override {}
  void reset(const tf2_ros::TimerHandle &) override {}
  void remove(const tf2_ros::TimerHandle &) override {removed.store(true);}
};

struct AsyncTeardown : testing::Test
{
  Namespace ns;
  shm_tf::GraphWriter writer{ns.writer};
  std::shared_ptr<DeferredTimer> timer = std::make_shared<DeferredTimer>();
  std::future<tf2_ros::TimerCallbackType> scheduled = timer->scheduled.get_future();
  std::unique_ptr<shm_tf_ros::Buffer> buffer = std::make_unique<shm_tf_ros::Buffer>(ns.client);

  void SetUp() override
  {
    buffer->setCreateTimerInterface(timer);
    insert(writer, 10, 1);
  }
};
}  // namespace

TEST(AsyncBuffer, TransformableRequestPreservesCallbackArguments)
{
  Namespace ns;
  shm_tf::GraphWriter writer(ns.writer);
  std::promise<tf2::TransformableRequestHandle> delivered;
  auto received = delivered.get_future();
  shm_tf_ros::Buffer buffer(ns.client);
  const auto handle = buffer.addTransformableRequest(
    [&](auto id, const auto & target, const auto & source, auto time, auto result) {
      EXPECT_EQ(target, "map");
      EXPECT_EQ(source, "sensor");
      EXPECT_EQ(time, stamp(10));
      EXPECT_EQ(result, shm_tf_ros::Buffer::TransformableResult::TransformAvailable);
      delivered.set_value(id);
    }, "map", "sensor", stamp(10));
  ASSERT_NE(handle, 0U);
  insert(writer, 10, 1);
  ASSERT_EQ(received.wait_for(2s), std::future_status::ready);
  EXPECT_EQ(received.get(), handle);

  EXPECT_EQ(buffer.addTransformableRequest(
    [](auto...) {ADD_FAILURE() << "Ready requests must not invoke the callback";},
    "map", "sensor", stamp(10)), 0U);
}

TEST(AsyncBuffer, ReadyTimeoutCancellationAndClearing)
{
  Namespace ns;
  shm_tf::GraphWriter writer(ns.writer);
  shm_tf_ros::Buffer buffer(ns.client);
  insert(writer, 1000000000, 1);
  insert(writer, 2000000000, 2);
  insert(writer, 3000000000, 3);

  bool inline_ready = false;
  auto at_once = buffer.waitForTransform("map", "sensor", stamp(2000000000), 1s,
      [&](const auto & result) {inline_ready = result.get().transform.translation.x == 2;});
  EXPECT_TRUE(inline_ready);
  EXPECT_EQ(at_once.getHandle(), 0U);
  EXPECT_EQ(buffer.getAllFrameNames(), (std::vector<std::string>{"map", "sensor"}));
  EXPECT_NE(buffer.allFramesAsYAML().find("\"sensor\""), std::string::npos);
  EXPECT_DOUBLE_EQ(buffer.lookupVelocity("sensor", "map", stamp(2000000000), 1s).velocity.linear.x, 1);
  EXPECT_FALSE(buffer.setTransform(at_once.get(), "external"));
  std::vector<std::string> chain;
  buffer._chainAsVector("map", stamp(2000000000), "sensor", stamp(1000000000), "map", chain);
  EXPECT_EQ(chain, (std::vector<std::string>{"sensor", "map"}));
  tf2::TimePoint common;
  EXPECT_EQ(buffer._getLatestCommonTime(buffer._lookupFrameNumber("map"),
    buffer._lookupFrameNumber("sensor"), common, nullptr), tf2::TF2Error::TF2_NO_ERROR);
  EXPECT_EQ(common, stamp(3000000000));
  buffer.clear();
  EXPECT_TRUE(buffer.canTransform("map", "sensor", stamp(2000000000)));

  const rclcpp::Time ros_time(2, 0, RCL_ROS_TIME);
  const auto ros_timeout = rclcpp::Duration::from_seconds(1.0);
  EXPECT_TRUE(buffer.canTransform("map", "sensor", ros_time, ros_timeout));
  EXPECT_DOUBLE_EQ(buffer.lookupTransform("map", "sensor", ros_time, ros_timeout)
    .transform.translation.x, 2.0);
  EXPECT_DOUBLE_EQ(buffer.lookupTransform("sensor", ros_time, "sensor",
    rclcpp::Time(1, 0, RCL_ROS_TIME), "map", ros_timeout).transform.translation.x, -1.0);
  EXPECT_DOUBLE_EQ(buffer.lookupVelocity("sensor", "map", ros_time, ros_timeout)
    .velocity.linear.x, 1.0);
  EXPECT_DOUBLE_EQ(buffer.waitForTransform("map", "sensor", ros_time, ros_timeout, {}).get()
    .transform.translation.x, 2.0);

  std::promise<double> delivered;
  auto delivered_value = delivered.get_future();
  auto pending = buffer.waitForTransform("map", "sensor", stamp(4000000000), 1s,
      [&](const auto & result) {delivered.set_value(result.get().transform.translation.x);});
  insert(writer, 4000000000, 4);
  ASSERT_EQ(delivered_value.wait_for(1s), std::future_status::ready);
  EXPECT_DOUBLE_EQ(delivered_value.get(), 4);
  EXPECT_EQ(pending.wait_for(0ns), std::future_status::ready);

  auto timeout = buffer.waitForTransform("map", "sensor", stamp(5000000000), 10ms, {});
  ASSERT_EQ(timeout.wait_for(1s), std::future_status::ready);
  EXPECT_THROW(timeout.get(), tf2::TimeoutException);

  std::atomic<bool> unexpected{false};
  auto cancelled = buffer.waitForTransform("map", "sensor", stamp(5000000000), 10s,
      [&](const auto &) {unexpected.store(true);});
  buffer.cancel(cancelled);
  EXPECT_THROW(cancelled.get(), tf2::LookupException);
  insert(writer, 5000000000, 5);
  EXPECT_FALSE(unexpected.load());
}

TEST(AsyncBuffer, CancelsWhileWaitingForFirstListener)
{
  Namespace ns;
  auto buffer = std::make_unique<shm_tf_ros::Buffer>(ns.client);
  auto future = buffer->waitForTransform("map", "sensor", stamp(100), tf2::Duration::max(), {});
  std::this_thread::sleep_for(10ms);
  buffer.reset();
  ASSERT_EQ(future.wait_for(1s), std::future_status::ready);
  EXPECT_THROW(future.get(), tf2::LookupException);
}

TEST(AsyncBuffer, ConcurrentFuturesAcrossBuffersCancelAndWakeIndependently)
{
  Namespace ns;
  auto first = std::make_unique<shm_tf_ros::Buffer>(ns.client);
  shm_tf_ros::Buffer second(ns.client);
  std::vector<tf2_ros::TransformStampedFuture> futures;
  for (int i = 0; i < 32; ++i) {
    futures.push_back(second.waitForTransform("map", "sensor", stamp(100), 2s, {}));
  }
  auto stopped = first->waitForTransform("map", "sensor", stamp(100), 2s, {});
  first.reset();
  ASSERT_EQ(stopped.wait_for(1s), std::future_status::ready);
  EXPECT_THROW(stopped.get(), tf2::LookupException);
  for (std::size_t i = 0; i < futures.size(); i += 2) {second.cancel(futures[i]);}

  shm_tf::GraphWriter writer(ns.writer);
  insert(writer, 100, 4);
  for (std::size_t i = 0; i < futures.size(); ++i) {
    ASSERT_EQ(futures[i].wait_for(1s), std::future_status::ready);
    if (i % 2) {
      EXPECT_DOUBLE_EQ(futures[i].get().transform.translation.x, 4);
    } else {
      EXPECT_THROW(futures[i].get(), tf2::LookupException);
    }
  }
}

TEST(AsyncBuffer, DeferredFuturesWithManyDistinctRingNotifications)
{
  Namespace ns;
  const auto count = shm_tf::AsyncWaiter::supported() ? 128U : 8U;
  ns.writer.max_frames = count + 1;
  shm_tf::GraphWriter writer(ns.writer);
  shm_tf_ros::Buffer buffer(ns.client);
  const auto frame = [](unsigned i) {return "sensor_" + std::to_string(i);};
  for (unsigned i = 0; i < count; ++i) {
    ASSERT_EQ(writer.insert("map", frame(i), 10, {}).status, shm_tf::InsertStatus::accepted);
  }
  std::vector<tf2_ros::TransformStampedFuture> futures;
  for (unsigned i = 0; i < count; ++i) {
    futures.push_back(buffer.waitForTransform("map", frame(i), stamp(20), 2s, {}));
  }
  for (unsigned i = count; i > 0; --i) {
    ASSERT_EQ(writer.insert("map", frame(i - 1), 20, {}).status, shm_tf::InsertStatus::accepted);
  }
  for (unsigned i = 0; i < count; ++i) {
    ASSERT_EQ(futures[i].wait_for(1s), std::future_status::ready);
    EXPECT_EQ(futures[i].get().child_frame_id, frame(i));
  }
}

TEST_F(AsyncTeardown, DropsQueuedCallbackOnDestruction)
{
  std::promise<void> finish_creation, destroying;
  timer->finish_creation = finish_creation.get_future().share();
  auto destruction_started = destroying.get_future();
  std::atomic<bool> delivered{false};
  const auto pending = buffer->waitForTransform("map", "sensor", stamp(20), 5s,
      [&](const auto &) {delivered.store(true);});
  insert(writer, 20, 2);
  const auto scheduled_status = scheduled.wait_for(2s);
  if (scheduled_status != std::future_status::ready) {finish_creation.set_value();}
  ASSERT_EQ(scheduled_status, std::future_status::ready);
  auto dispatch = scheduled.get();
  // Destroy the buffer after the timer callback is queued but before its handle is published.
  auto destructor = std::async(std::launch::async, [&, owner = std::move(buffer)]() mutable {
      destroying.set_value();
      owner.reset();
    });
  EXPECT_EQ(destruction_started.wait_for(2s), std::future_status::ready);
  EXPECT_EQ(destructor.wait_for(50ms), std::future_status::timeout);
  finish_creation.set_value();
  ASSERT_EQ(destructor.wait_for(2s), std::future_status::ready);
  destructor.get();
  EXPECT_TRUE(timer->removed.load());
  dispatch(DeferredTimer::id);
  EXPECT_FALSE(delivered.load());
  EXPECT_DOUBLE_EQ(pending.get().transform.translation.x, 2);
}

TEST_F(AsyncTeardown, WaitsForRunningExecutorCallbackOnDestruction)
{
  std::promise<void> entered, release, destroying;
  auto entered_callback = entered.get_future();
  auto release_callback = release.get_future();
  auto destruction_started = destroying.get_future();
  buffer->waitForTransform("map", "sensor", stamp(20), 5s, [&](const auto &) {
      entered.set_value();
      release_callback.wait();
    });
  insert(writer, 20, 2);
  ASSERT_EQ(scheduled.wait_for(2s), std::future_status::ready);
  auto executor = std::async(std::launch::async, [dispatch = scheduled.get()] {
      dispatch(DeferredTimer::id);
    });
  const auto entered_status = entered_callback.wait_for(2s);
  if (entered_status != std::future_status::ready) {release.set_value();}
  ASSERT_EQ(entered_status, std::future_status::ready);
  auto destructor = std::async(std::launch::async, [&, owner = std::move(buffer)]() mutable {
      destroying.set_value();
      owner.reset();
    });
  EXPECT_EQ(destruction_started.wait_for(2s), std::future_status::ready);
  EXPECT_EQ(destructor.wait_for(50ms), std::future_status::timeout);
  release.set_value();
  EXPECT_EQ(executor.wait_for(2s), std::future_status::ready);
  EXPECT_EQ(destructor.wait_for(2s), std::future_status::ready);
}

TEST_F(AsyncTeardown, CanDestroyBufferFromItsOwnCallback)
{
  const auto pending = buffer->waitForTransform("map", "sensor", stamp(20), 5s,
      [&](const auto &) {buffer.reset();});
  insert(writer, 20, 2);
  ASSERT_EQ(scheduled.wait_for(2s), std::future_status::ready);
  scheduled.get()(DeferredTimer::id);
  EXPECT_EQ(buffer, nullptr);
  EXPECT_DOUBLE_EQ(pending.get().transform.translation.x, 2);
}

TEST(AsyncBuffer, SharesBoundedTimerBatchesOnlyInMutuallyExclusiveGroups)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr, rclcpp::InitOptions());
  rclcpp::Node node("shm_tf_batch_test", rclcpp::NodeOptions().context(context));
  rclcpp::ExecutorOptions options;
  options.context = context;
  using Group = rclcpp::CallbackGroupType;
  for (const auto type : {Group::MutuallyExclusive, Group::Reentrant}) {
    auto group = node.create_callback_group(type, false);
    rclcpp::executors::SingleThreadedExecutor executor(options);
    executor.add_callback_group(group, node.get_node_base_interface());
    Namespace ns(context->get_domain_id());
    shm_tf::GraphWriter writer(ns.writer);
    insert(writer, 10, 1);
    std::vector<unsigned> calls(35);
    shm_tf_ros::CompatibleBuffer buffer(node, ns.client, group);
    std::vector<tf2_ros::TransformStampedFuture> futures;
    for (std::size_t i = 0; i < calls.size(); ++i) {
      futures.push_back(buffer.waitForTransform("map", "sensor", stamp(20), 5s,
          [&, i](const auto & future) {
            EXPECT_DOUBLE_EQ(future.get().transform.translation.x, 2);
            ++calls[i];
          }));
    }
    // Hold the executor until the burst is ready, then cancel one queued callback.
    insert(writer, 20, 2);
    for (auto & future : futures) {ASSERT_EQ(future.wait_for(2s), std::future_status::ready);}
    buffer.cancel(futures[0]);
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    std::size_t delivered = 0, largest = 0;
    while (delivered < calls.size() - 1 && std::chrono::steady_clock::now() < deadline) {
      executor.spin_once(10ms);
      const std::size_t total = std::count(calls.begin(), calls.end(), 1U);
      largest = std::max(largest, total - delivered);
      delivered = total;
    }
    if (type == Group::Reentrant) {
      EXPECT_EQ(largest, 1U);
    } else {
      EXPECT_LE(largest, 32U);
      // The shared worker schedules each handoff before resolving the next future.
      if (shm_tf::AsyncWaiter::supported()) {EXPECT_GT(largest, 1U);}
    }
    EXPECT_EQ(calls[0], 0U);
    EXPECT_EQ(delivered, calls.size() - 1);
  }
  context->shutdown("test completed");
}

template<class Reader, class FilterBuffer = Reader>
void check_deferred_message_filter()
{
  auto context = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions init_options;
  context->init(0, nullptr, init_options);
  rclcpp::NodeOptions node_options;
  node_options.context(context);
  const auto node = std::make_shared<rclcpp::Node>("shm_tf_message_filter_test", node_options);
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(node);

  Namespace ns(context->get_domain_id());
  shm_tf::GraphWriter writer(ns.writer);
  ns.client.domain_id.reset();
  ns.client.use_futex_waitv = false;
  Reader buffer(*node, ns.client);
  insert(writer, 1000000000, 1);
  auto override_options = ns.client;
  override_options.domain_id = context->get_domain_id() + 1;
  ns.writer.domain_id = override_options.domain_id;
  shm_tf::GraphWriter override_writer(ns.writer);
  insert(override_writer, 1000000000, 9);
  shm_tf_ros::Buffer override_buffer(*node, override_options);
  EXPECT_DOUBLE_EQ(
    override_buffer.lookupTransform("map", "sensor", stamp(1000000000), tf2::Duration::zero())
    .transform.translation.x, 9);
  using Point = geometry_msgs::msg::PointStamped;
  using Filter = tf2_ros::MessageFilter<Point, FilterBuffer>;
  Filter filter(buffer, "map", 4, message_filter_node<Filter>(node, 0), 2s);
  unsigned delivered = 0;
  filter.registerCallback([&](const std::shared_ptr<const Point> & point) {
      EXPECT_EQ(point->header.stamp.sec, 2);
      ++delivered;
    });
  auto point = std::make_shared<Point>();
  point->header.frame_id = "sensor";
  point->header.stamp.sec = 2;
  filter.add(point);
  EXPECT_EQ(delivered, 0U);
  insert(writer, 2000000000, 2);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!delivered && std::chrono::steady_clock::now() < deadline) {executor.spin_once(10ms);}
  EXPECT_EQ(delivered, 1U);

  point = std::make_shared<Point>(*point);
  point->header.stamp.sec = 3;
  filter.add(point);
  filter.clear();
  insert(writer, 3000000000, 3);
  executor.spin_some();
  EXPECT_EQ(delivered, 1U);
  executor.remove_node(node);
  context->shutdown("test completed");
}

TEST(AsyncBuffer, MessageFilterWithDeferredTransformOnSingleFutexFallback)
{
  check_deferred_message_filter<shm_tf_ros::Buffer>();
}

TEST(AsyncBuffer, StockMessageFilterUsesCompatibleBuffer)
{
  check_deferred_message_filter<shm_tf_ros::CompatibleBuffer, tf2_ros::Buffer>();
}

TEST(AsyncBuffer, RosContextShutdownInterruptsSynchronousLookups)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr, rclcpp::InitOptions());
  auto node = std::make_shared<rclcpp::Node>("shm_tf_shutdown_test", rclcpp::NodeOptions().context(context));
  Namespace ns(context->get_domain_id());
  Namespace absent(context->get_domain_id());
  shm_tf::GraphWriter writer(ns.writer);
  insert(writer, 1000000000, 1);
  ns.client.use_futex_waitv = false;
  shm_tf_ros::Buffer known(*node, ns.client), undiscovered(*node, absent.client);
  auto deferred = undiscovered.waitForTransform("map", "sensor", stamp(2000000000), 5s, {});
  auto wait = [](shm_tf_ros::Buffer & buffer) {
      try {
        buffer.lookupTransform("map", "sensor", stamp(2000000000), 5s);
      } catch (const tf2::LookupException &) {
        return true;
      } catch (const tf2::TransformException &) {
        return false;
      }
      return false;
    };
  auto ring = std::async(std::launch::async, [&] {return wait(known);});
  auto discovery = std::async(std::launch::async, [&] {return wait(undiscovered);});
  std::this_thread::sleep_for(20ms);
  context->shutdown("test cancellation");
  EXPECT_EQ(ring.wait_for(1s), std::future_status::ready);
  EXPECT_EQ(discovery.wait_for(1s), std::future_status::ready);
  EXPECT_TRUE(ring.get());
  EXPECT_TRUE(discovery.get());
  ASSERT_EQ(deferred.wait_for(1s), std::future_status::ready);
  EXPECT_THROW(deferred.get(), tf2::LookupException);
}

TEST(AsyncBuffer, FullWaitUsesBothStampsAndOneCancellationHandle)
{
  for (const bool vector_wait : {false, true}) {
    Namespace ns;
    ns.client.use_futex_waitv = vector_wait;
    shm_tf::GraphWriter writer(ns.writer);
    shm_tf_ros::Buffer buffer(ns.client);
    insert(writer, 10, 1);
    auto future = buffer.waitForTransform("sensor", stamp(30), "sensor", stamp(20), "map", 2s, {});
    insert(writer, 20, 2);
    EXPECT_EQ(future.wait_for(5ms), std::future_status::timeout);
    insert(writer, 30, 3);
    ASSERT_EQ(future.wait_for(1s), std::future_status::ready);
    EXPECT_DOUBLE_EQ(future.get().transform.translation.x, -1.0);
    EXPECT_EQ(future.get().header.stamp.nanosec, 30U);
    auto immediate = buffer.waitForTransform("sensor", rclcpp::Time(30), "sensor",
        rclcpp::Time(20), "map", rclcpp::Duration::from_seconds(1), {});
    EXPECT_EQ(immediate.get(), future.get());
    auto invalid = buffer.waitForTransform("sensor", stamp(30), "sensor", stamp(20), "", 1s, {});
    EXPECT_THROW(invalid.get(), tf2::InvalidArgumentException);
    auto timed = buffer.waitForTransform("sensor", stamp(40), "sensor", stamp(20), "map", 10ms, {});
    EXPECT_THROW(timed.get(), tf2::TimeoutException);
    auto pending = buffer.waitForTransform("sensor", stamp(40), "sensor", stamp(20), "map", 1s, {});
    buffer.cancel(pending);
    EXPECT_THROW(pending.get(), tf2::LookupException);
  }
}
