// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Exercise native lookup, time travel, reset, and restart behavior.

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <future>
#include <sstream>
#include <thread>
#include <unistd.h>

#include "shm_tf_core/async_waiter.hpp"
#include "shm_tf_core/buffer.hpp"
#include "shm_tf_core/transform_writer.hpp"

using namespace shm_tf;
using namespace std::chrono_literals;

namespace
{
struct Config
{
  WriterOptions writer;
  BufferOptions reader;

  Config()
  {
    writer.shm_namespace = "core_" + std::to_string(getpid()) + "_" +
      std::to_string(monotonic_now_ns());
    writer.max_frames = 32;
    reader.shm_namespace = writer.shm_namespace;
  }
};

Pose x(double value)
{
  return {Eigen::Quaterniond::Identity(), Eigen::Vector3d(value, 0, 0)};
}

// Count the read-only reader mappings while excluding the writable writer mapping.
std::size_t reader_ring_mappings(const GraphWriter & writer, const char * kind = "_frame_")
{
  const auto prefix = "/dev/shm/" + writer.graph().instance_id + kind;
  std::ifstream maps("/proc/self/maps");
  std::size_t count = 0;
  for (std::string line; std::getline(maps, line);) {
    if (line.find(prefix) == std::string::npos) {continue;}
    std::istringstream entry(line);
    std::string address_range, permissions;
    entry >> address_range >> permissions;
    if (permissions == "r--s") {++count;}
  }
  return count;
}
}  // namespace

TEST(Buffer, CompletedRequestReleasesItsWaiterWithoutAnotherWake)
{
  if (!AsyncWaiter::supported()) {GTEST_SKIP() << "Requires futex_waitv";}
  Config config;
  Buffer buffer(config.reader);
  auto waiter = buffer.asyncWaiter();
  ASSERT_TRUE(waiter);
  std::weak_ptr<AsyncWaiter> lifetime = waiter;
  // Like the ROS adapter, the completion keeps the waiter alive until delivery.
  auto completed = std::make_shared<std::promise<void>>();
  auto ready = completed->get_future();
  ASSERT_TRUE(waiter->add(AsyncWaiter::nextId(), Deadline::max(),
      [] {return Buffer::LookupObservation{};},
      [waiter, completed](auto) {completed->set_value();}));
  waiter.reset();
  ASSERT_EQ(ready.wait_for(2s), std::future_status::ready);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!lifetime.expired() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_TRUE(lifetime.expired());
}

TEST(Buffer, IdentityBeforeFrameRegistration)
{
  Config config;
  GraphWriter writer(config.writer);
  Buffer buffer(config.reader);

  const auto initial = buffer.lookupTransform("map", "map", 17, 1s);
  ASSERT_TRUE(initial);
  EXPECT_EQ(initial.timestamp, 17);
  EXPECT_TRUE(initial.pose.matrix().isIdentity());
  const auto latest = buffer.observeLookup("map", "map", latest_time);
  ASSERT_TRUE(latest.result);
  EXPECT_EQ(latest.result.timestamp, latest_time);
  EXPECT_FALSE(latest.retryable);
  EXPECT_FALSE(buffer.getFrameId("map"));
  EXPECT_EQ(buffer.lookupTransform("map", "odom", 17).status, Status::unknown_frame);
  for (const auto & invalid : {std::string{}, std::string{"/map"},
    std::string{"map\0hidden", 10}, std::string(frame_name_bytes, 'x')})
  {
    EXPECT_EQ(buffer.lookupTransform(invalid, invalid, 17).status, Status::unknown_frame);
  }

  ASSERT_EQ(writer.insert("world", "map", 20, x(4)).status, InsertStatus::accepted);
  const auto registered = buffer.lookupTransform("map", "map", latest_time);
  ASSERT_TRUE(registered);
  EXPECT_EQ(registered.timestamp, 20);
  EXPECT_TRUE(registered.pose.matrix().isIdentity());
}

TEST(Buffer, RechecksFrameNamesAcrossCollisionsNamespacesAndRestarts)
{
  Config first, second;
  auto writer = std::make_unique<GraphWriter>(first.writer);
  GraphWriter other(second.writer);
  Buffer a(first.reader), b(second.reader);
  writer->insert("map", "left", 1, x(1));
  writer->insert("map", "rear", 1, x(2));
  other.insert("map", "rear", 1, x(3));
  other.insert("map", "left", 1, x(4));

  // Same-length names share a hint slot. The two graphs assign opposite IDs.
  for (int i = 0; i < 2; ++i) {
    EXPECT_DOUBLE_EQ(a.lookupTransform("map", "left", 1).pose.translation.x(), 1);
    EXPECT_DOUBLE_EQ(a.lookupTransform("map", "rear", 1).pose.translation.x(), 2);
    EXPECT_DOUBLE_EQ(b.lookupTransform("map", "rear", 1).pose.translation.x(), 3);
    EXPECT_DOUBLE_EQ(b.lookupTransform("map", "left", 1).pose.translation.x(), 4);
  }

  writer.reset();
  GraphWriter replacement(first.writer);
  replacement.insert("new", "base", 1, x(5));
  const auto missing = a.inspectLookup("map", "left", 1);
  EXPECT_EQ(missing.result.status, Status::unknown_frame);
  EXPECT_TRUE(missing.unknown_target);
  EXPECT_TRUE(missing.unknown_source);
  EXPECT_FALSE(a.canTransform("map", "left", 1));
  replacement.insert("map", "left", 1, x(6));
  ASSERT_TRUE(a.canTransform("map", "left", 1));
  EXPECT_DOUBLE_EQ(a.lookupTransform("map", "left", 1).pose.translation.x(), 6);
}

TEST(Buffer, WatchesPathChangesAndListenerRestart)
{
  for (const bool use_waitv : {false, true}) {
    SCOPED_TRACE(use_waitv);
    Config config;
    config.reader.use_futex_waitv = use_waitv;
    auto writer = std::make_unique<GraphWriter>(config.writer);
    Buffer buffer(config.reader);
    auto initial = std::async(std::launch::async, [&] {
        return buffer.waitForTransformChange("world", "sensor", nullptr, 2s);
      });
    EXPECT_EQ(initial.wait_for(15ms), std::future_status::timeout);
    writer->insert("world", "base", 1, x(2), true);
    writer->insert("base", "mount", 1, x(1), true);
    writer->insert("mount", "sensor", 10, x(3));
    const auto first = initial.get();
    ASSERT_TRUE(first) << describe(first.status);
    EXPECT_EQ(first.timestamp, 10);
    EXPECT_DOUBLE_EQ(first.pose.translation.x(), 6);

    auto waiting = std::async(std::launch::async, [&] {
        return buffer.waitForTransformChange("world", "sensor", &first, 2s);
      });
    writer->insert("world", "other", 12, x(100));
    EXPECT_EQ(waiting.wait_for(15ms), std::future_status::timeout);
    writer->insert("base", "mount", 1, x(2), true);
    const auto changed = waiting.get();
    ASSERT_TRUE(changed) << describe(changed.status);
    EXPECT_EQ(changed.timestamp, first.timestamp);
    EXPECT_DOUBLE_EQ(changed.pose.translation.x(), 7);
    EXPECT_EQ(buffer.waitForTransformChange("world", "sensor", &changed, 5ms).status,
      Status::timeout);

    auto reconnecting = std::async(std::launch::async, [&] {
        return buffer.waitForTransformChange("world", "sensor", &changed, 2s);
      });
    EXPECT_EQ(reconnecting.wait_for(15ms), std::future_status::timeout);
    writer.reset();
    writer = std::make_unique<GraphWriter>(config.writer);
    writer->insert("world", "sensor", 5, x(9));
    const auto reconnected = reconnecting.get();
    ASSERT_TRUE(reconnected) << describe(reconnected.status);
    EXPECT_EQ(reconnected.timestamp, 5);
    EXPECT_DOUBLE_EQ(reconnected.pose.translation.x(), 9);

    Cancellation cancel;
    auto cancelled = std::async(std::launch::async, [&] {
        return buffer.waitForTransformChange("world", "sensor", &reconnected, 2s, &cancel);
      });
    EXPECT_EQ(cancelled.wait_for(15ms), std::future_status::timeout);
    cancel.cancel();
    EXPECT_EQ(cancelled.get().status, Status::cancelled);
  }
}

TEST(Buffer, ComposesRotatedPathsInBothDirectionsAndAcrossBranches)
{
  Config config;
  GraphWriter writer(config.writer);
  Buffer buffer(config.reader);
  const Pose mount{Eigen::Quaterniond(Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ())), {1, 2, 3}};
  const Pose sensor{Eigen::Quaterniond(Eigen::AngleAxisd(-0.3, Eigen::Vector3d::UnitY())), {2, 1, 0}};
  writer.insert("world", "base", 10, x(4));
  writer.insert("base", "mount", 1, mount, true);
  writer.insert("mount", "sensor", 1, sensor, true);
  writer.insert("world", "other", 10, sensor);

  const auto check = [&](const char * target, const char * source, const Pose & expected) {
      const auto result = buffer.lookupTransform(target, source, latest_time);
      ASSERT_TRUE(result);
      EXPECT_EQ(result.timestamp, 10);
      EXPECT_TRUE(result.pose.matrix().isApprox(expected.matrix(), 1e-12));
    };
  const auto pose = x(4) * mount * sensor;
  check("world", "sensor", pose);
  check("sensor", "world", pose.inverse());
  check("other", "sensor", sensor.inverse() * pose);
  writer.insert("base", "mount", 2, x(5), true);
  check("world", "sensor", x(4) * x(5) * sensor);
}

TEST(Buffer, CommonTimeAndHistoricalParents)
{
  Config config;
  GraphWriter writer(config.writer);
  Buffer buffer(config.reader);
  writer.insert("world", "a", 10, x(10));
  writer.insert("world", "a", 20, x(20));
  writer.insert("a", "child", 10, x(1));
  writer.insert("a", "child", 15, x(2));
  writer.insert("world", "mount", 1, x(100), true);
  const auto world = buffer.getFrameId("world");
  const auto child = buffer.getFrameId("child");
  ASSERT_EQ(buffer.prepare(world, child), Status::ok);
  auto result = buffer.lookupTransform(world, child, 0);
  ASSERT_TRUE(result);
  EXPECT_EQ(result.timestamp, 15);
  EXPECT_DOUBLE_EQ(result.pose.translation.x(), 17);
  const auto matrix = buffer.lookupMatrix(world, child, 0);
  ASSERT_TRUE(matrix);
  EXPECT_DOUBLE_EQ(matrix.matrix(0, 3), 17);
  Eigen::Matrix4d output;
  ASSERT_TRUE(buffer.lookupMatrix(output, world, child, 0));
  EXPECT_DOUBLE_EQ(output(0, 3), 17);
  writer.insert("mount", "child", 20, x(3));
  result = buffer.lookupTransform(world, child, 18);
  ASSERT_TRUE(result);
  EXPECT_DOUBLE_EQ(result.pose.translation.x(), 20);
  result = buffer.lookupTransform(child, world, 20);
  ASSERT_TRUE(result);
  EXPECT_DOUBLE_EQ(result.pose.translation.x(), -103);
  EXPECT_EQ(buffer.lookupTransform(world, child, 7).status, Status::past);
  EXPECT_EQ(buffer.lookupTransform("other", "child", 7).status, Status::unknown_frame);
}

TEST(Buffer, LatestCommonTimeSpansBothLegsAndCanBeZero)
{
  Config config;
  GraphWriter writer(config.writer);
  Buffer buffer(config.reader);
  writer.insert("world", "left", -10, x(10));
  writer.insert("world", "left", 10, x(30));
  writer.insert("world", "right", 0, x(4));
  writer.insert("right", "sensor", -50, x(1), true);
  const auto left = buffer.getFrameId("left");
  const auto sensor = buffer.getFrameId("sensor");
  ASSERT_EQ(buffer.prepare(left, sensor), Status::ok);

  // The common time is an exact zero, so the left edge must interpolate.
  const auto zero = buffer.lookupTransform(left, sensor, latest_time);
  ASSERT_TRUE(zero);
  EXPECT_EQ(zero.timestamp, 0);
  EXPECT_DOUBLE_EQ(zero.pose.translation.x(), -15);

  writer.insert("world", "right", 20, x(8));
  const auto shifted = buffer.lookupTransform(left, sensor, latest_time, 1s);
  ASSERT_TRUE(shifted);
  EXPECT_EQ(shifted.timestamp, 10);
  EXPECT_DOUBLE_EQ(shifted.pose.translation.x(), -23);

  writer.reset();
  EXPECT_EQ(buffer.lookupTransform(left, sensor, latest_time).status, Status::empty);
}

TEST(Buffer, LatestCommonTimeUsesTheParentAtThatTime)
{
  Config config;
  GraphWriter writer(config.writer);
  Buffer buffer(config.reader);
  writer.insert("world", "old_mount", 1, x(10), true);
  writer.insert("world", "new_mount", 15, x(100));
  writer.insert("old_mount", "sensor", 10, x(2));
  writer.insert("new_mount", "sensor", 20, x(3));
  const auto world = buffer.getFrameId("world");
  const auto sensor = buffer.getFrameId("sensor");
  ASSERT_EQ(buffer.prepare(world, sensor), Status::ok);

  const auto result = buffer.lookupTransform(world, sensor, latest_time);
  ASSERT_TRUE(result);
  EXPECT_EQ(result.timestamp, 15);
  EXPECT_DOUBLE_EQ(result.pose.translation.x(), 12);
}

TEST(Buffer, LookupInspectionFollowsHistoricalParentsAndReportsLimitingRing)
{
  Config config;
  GraphWriter writer(config.writer);
  Buffer buffer(config.reader);
  writer.insert("world", "old_parent", 20, x(1));
  writer.insert("world", "old_parent", 30, x(1));
  writer.insert("world", "new_parent", 1, x(2), true);
  writer.insert("old_parent", "child", 10, x(3));
  writer.insert("new_parent", "child", 40, x(4));

  for (const auto stamp : {15, 35}) {
    for (const auto reversed : {false, true}) {
      const auto target = reversed ? "child" : "world";
      const auto source = reversed ? "world" : "child";
      const auto inspection = buffer.inspectLookup(target, source, stamp);
      EXPECT_EQ(inspection.result.status, stamp == 15 ? Status::past : Status::future);
      EXPECT_EQ(inspection.child, "old_parent");
      EXPECT_EQ(inspection.current_parent, "world");
      EXPECT_EQ(inspection.requested, stamp);
      ASSERT_TRUE(inspection.history);
      EXPECT_EQ(inspection.history->oldest, 20);
      EXPECT_EQ(inspection.history->newest, 30);
    }
  }

  // An edge above the historical common ancestor cannot block a valid lookup.
  const auto success = buffer.inspectLookup("old_parent", "child", 15);
  EXPECT_EQ(success.result.status, Status::ok);
  EXPECT_TRUE(success.child.empty());

  writer.insert("world", "short_history", 20, x(1));
  writer.insert("short_history", "slow_child", 10, x(2));
  const auto latest = buffer.inspectLookup("world", "slow_child", latest_time);
  EXPECT_EQ(latest.result.status, Status::past);
  EXPECT_EQ(latest.child, "short_history");
  EXPECT_EQ(latest.requested, 10);

  const auto unknown = buffer.inspectLookup("missing", "child", latest_time);
  EXPECT_EQ(unknown.result.status, Status::unknown_frame);
  EXPECT_TRUE(unknown.unknown_target);
  EXPECT_FALSE(unknown.unknown_source);
}

TEST(Buffer, AvailabilityAndBatchMatchHistoricalLookupsAcrossBranches)
{
  Config config;
  GraphWriter writer(config.writer);
  Buffer buffer(config.reader);
  for (int i = 0; i < 16; ++i) {
    writer.insert("world", "unused" + std::to_string(i), 1, {}, true);
  }
  writer.insert("world", "left", 10, x(1));
  writer.insert("world", "left", 30, x(3));
  writer.insert("world", "right", 1, x(20), true);
  writer.insert("left", "sensor", 10, x(4));
  writer.insert("right", "sensor", 20, x(5));
  writer.insert("world", "target", 10, x(10));
  writer.insert("world", "target", 25, x(25));
  const auto target = buffer.getFrameId("target");
  const auto sensor = buffer.getFrameId("sensor");
  const auto world = buffer.getFrameId("world");
  ASSERT_EQ(buffer.prepare(target, sensor), Status::ok);
  for (Timestamp time : {0, 5, 10, 15, 20, 21, 30}) {
    const auto expected = buffer.lookupTransform(target, sensor, time).status;
    EXPECT_EQ(buffer.transformStatus(target, sensor, time), expected);
    EXPECT_EQ(buffer.transformStatus("target", "sensor", time), expected);
    const auto full = buffer.lookupTransform(target, 15, sensor, time, world).status;
    EXPECT_EQ(buffer.transformStatus(target, 15, sensor, time, world), full);
    EXPECT_EQ(buffer.transformStatus("target", 15, "sensor", time, "world"), full);
  }
  const Timestamp times[] = {20, 15, 10, 18, 0};
  double points[15]{}, output[15]{};
  ASSERT_TRUE(buffer.batch(target, sensor, times, 5, output, points));
  for (int i = 0; i < 5; ++i) {
    const auto result = buffer.lookupTransform(target, sensor, times[i]);
    ASSERT_TRUE(result);
    EXPECT_DOUBLE_EQ(output[i * 3], result.pose.translation.x());
  }
  writer.insert("world", "late", 40, x(40));
  EXPECT_EQ(buffer.transformStatus("late", "sensor", 0), Status::past);
  EXPECT_EQ(buffer.transformStatus("target", "sensor", 99, 2ms), Status::timeout);
}

TEST(Buffer, QueuedWriterReleasesRegistryAfterConnecting)
{
  Config config;
  config.writer.transform_writers["tags"] = {{"tag_"}};
  GraphWriter writer(config.writer);
  TransformWriter producer(config.writer, "tags");
  EXPECT_EQ(reader_ring_mappings(writer, "_registry"), 0U);
  Buffer reader(config.reader);
  ASSERT_EQ(producer.try_enqueue("world", "tag_1", 1, {}), EnqueueStatus::queued);
  EXPECT_TRUE(reader.canTransform("world", "tag_1", 1, 2s));
  EXPECT_EQ(reader_ring_mappings(writer, "_registry"), 1U);
}

TEST(Buffer, FullAndSortedBatch)
{
  Config config;
  GraphWriter writer(config.writer);
  Buffer buffer(config.reader);
  for (auto time : {10, 20, 30, 40, 50}) {
    writer.insert("fixed", "source", time, x(time));
    writer.insert("fixed", "target", time, x(time * 2));
  }
  const auto target = buffer.getFrameId("target");
  const auto source = buffer.getFrameId("source");
  const auto fixed = buffer.getFrameId("fixed");
  const auto result = buffer.lookupTransform(target, 35, source, 15, fixed);
  ASSERT_TRUE(result);
  EXPECT_EQ(result.timestamp, 35);
  EXPECT_DOUBLE_EQ(result.pose.translation.x(), -55);
  EXPECT_DOUBLE_EQ(buffer.lookupTransform(source, 35, source, 15, fixed).pose.translation.x(), -20);
  const Timestamp times[] = {11, 12, 19, 20, 29, 49, 15, 50, 0};
  double points[27]{}, output[27]{};
  ASSERT_TRUE(buffer.batch(target, 35, source, fixed, times, 9, output, points));
  for (std::size_t i = 0; i < 9; ++i) {
    EXPECT_DOUBLE_EQ(output[i * 3], (times[i] ? times[i] : 50) - 70);
  }
  EXPECT_DOUBLE_EQ(buffer.lookupTransform(target, 0, source, 20, fixed).pose.translation.x(), -80);
  const auto direct = buffer.lookupTransform(fixed, 35, source, 15, fixed);
  ASSERT_TRUE(direct);
  EXPECT_EQ(direct.timestamp, 35);
  EXPECT_DOUBLE_EQ(direct.pose.translation.x(), 15);
  EXPECT_DOUBLE_EQ(buffer.lookupTransform(target, 35, fixed, 15, fixed).pose.translation.x(), -70);
  ASSERT_TRUE(buffer.batch(fixed, 35, source, fixed, times, 9, output, points));
  for (std::size_t i = 0; i < 9; ++i) {
    EXPECT_DOUBLE_EQ(output[i * 3], times[i] ? times[i] : 50);
  }
}

TEST(Buffer, WaitsOnRingsAndGraphAndRejectsRetiredHandles)
{
  Config config;
  Buffer buffer(config.reader);
  auto unknown = std::async(std::launch::async, [&] {
      return buffer.lookupTransform("parent", "child", 10, 2s);
    });
  auto writer = std::make_unique<GraphWriter>(config.writer);
  writer->insert("parent", "child", 10, x(1));
  ASSERT_TRUE(unknown.get());
  const auto stale = buffer.getFrameId("child");
  auto pending = std::async(std::launch::async, [&] {
      return buffer.lookupTransform("parent", "child", 20, 2s);
    });
  std::this_thread::sleep_for(10ms);
  writer->insert("parent", "child", 20, x(2));
  ASSERT_TRUE(pending.get());
  EXPECT_EQ(buffer.lookupTransform("parent", "child", 30, 3ms).status, Status::timeout);
  auto blocked = std::async(std::launch::async, [&] {
      return buffer.lookupTransform("parent", "child", 30, 2s);
    });
  std::this_thread::sleep_for(10ms);
  writer.reset();
  EXPECT_EQ(blocked.get().status, Status::stopped);
  GraphWriter replacement(config.writer);
  replacement.insert("a", "b", 1, x(10));
  EXPECT_EQ(buffer.lookupTransform(buffer.getFrameId("a"), stale, 1).status, Status::stale_handle);
  EXPECT_EQ(buffer.transformStatus(buffer.getFrameId("a"), stale, 1), Status::stale_handle);
}

TEST(Buffer, ResetPreservesStaticAndInterruptsFullLookup)
{
  Config config;
  GraphWriter writer(config.writer);
  Buffer buffer(config.reader);
  writer.insert("world", "a", 10, x(10));
  writer.insert("world", "b", 10, x(20));
  writer.insert("world", "mount", 1, x(100), true);
  writer.insert("mount", "sensor", 1, x(25), true);
  auto blocked = std::async(std::launch::async, [&] {
      return buffer.lookupTransform("b", 20, "a", 10, "world", 2s);
    });
  std::this_thread::sleep_for(10ms);
  const auto id = buffer.getFrameId("a").id;
  const auto wakes = writer.frame_stats(id).wake_calls;
  writer.reset();
  EXPECT_EQ(writer.frame_stats(id).wake_calls, wakes + 1);
  writer.insert("world", "b", 20, x(200));
  writer.insert("world", "a", 10, x(100));
  const auto result = blocked.get();
  ASSERT_TRUE(result);
  EXPECT_DOUBLE_EQ(result.pose.translation.x(), -100);
  EXPECT_DOUBLE_EQ(buffer.lookupTransform("world", "sensor", 9).pose.translation.x(), 125);
  writer.insert("mount", "sensor", 2, x(12), true);
  EXPECT_DOUBLE_EQ(buffer.lookupTransform("world", "sensor", 9).pose.translation.x(), 112);
}

TEST(Buffer, SingleFutexFallbackWakesAndCancels)
{
  Config config;
  config.reader.use_futex_waitv = false;
  Buffer before_discovery(config.reader);
  auto initial = std::async(std::launch::async, [&] {
      return before_discovery.lookupTransform("map", "sensor", 20, 3s);
    });
  std::this_thread::sleep_for(20ms);
  before_discovery.close();
  EXPECT_EQ(initial.wait_for(1s), std::future_status::ready);
  EXPECT_EQ(initial.get().status, Status::stopped);

  GraphWriter writer(config.writer);
  ASSERT_EQ(writer.insert("map", "sensor", 10, x(1)).status, InsertStatus::accepted);
  Buffer buffer(config.reader);
  Cancellation cancellation;
  auto request = std::async(std::launch::async, [&] {
      return buffer.lookupTransform("map", "sensor", 20, 3s, &cancellation);
    });
  std::this_thread::sleep_for(20ms);
  ASSERT_EQ(writer.insert("map", "sensor", 20, x(2)).status, InsertStatus::accepted);
  EXPECT_EQ(request.wait_for(1s), std::future_status::ready);
  EXPECT_EQ(request.get().status, Status::ok);

  auto cancellable = std::async(std::launch::async, [&] {
      return buffer.lookupTransform("map", "sensor", 30, 3s, &cancellation);
    });
  std::this_thread::sleep_for(20ms);
  cancellation.cancel();
  EXPECT_EQ(cancellable.wait_for(1s), std::future_status::ready);
  EXPECT_EQ(cancellable.get().status, Status::cancelled);
  EXPECT_EQ(buffer.lookupTransform("map", "sensor", 30, 5ms).status, Status::timeout);
}

class GraphChangeWait : public testing::TestWithParam<bool> {};

TEST_P(GraphChangeWait, TracksStartupTopologyResetAndRestart)
{
  Config config;
  config.reader.use_futex_waitv = GetParam();
  Buffer buffer(config.reader);
  Buffer::GraphVersion current;
  EXPECT_EQ(buffer.waitForGraphChange({}, current), Status::timeout);
  auto startup = std::async(std::launch::async, [&] {
      return buffer.waitForGraphChange({}, current, 2s);
    });
  EXPECT_EQ(startup.wait_for(15ms), std::future_status::timeout);
  auto writer = std::make_unique<GraphWriter>(config.writer);
  EXPECT_EQ(startup.wait_for(1s), std::future_status::ready);
  ASSERT_EQ(startup.get(), Status::ok);
  ASSERT_NE(current.instance, 0U);
  const auto initial = current;

  auto added = std::async(std::launch::async, [&] {
      return buffer.waitForGraphChange(initial, current, 2s);
    });
  EXPECT_EQ(added.wait_for(15ms), std::future_status::timeout);
  ASSERT_EQ(writer->insert("map", "sensor", 10, x(1)).status, InsertStatus::accepted);
  EXPECT_EQ(added.wait_for(1s), std::future_status::ready);
  ASSERT_EQ(added.get(), Status::ok);
  EXPECT_EQ(current.instance, initial.instance);
  EXPECT_GT(current.revision, initial.revision);
  EXPECT_EQ(reader_ring_mappings(*writer), 0U);

  const auto registered = current;
  auto next = std::async(std::launch::async, [&] {
      return buffer.waitForGraphChange(registered, current, 2s);
    });
  EXPECT_EQ(next.wait_for(15ms), std::future_status::timeout);
  ASSERT_EQ(writer->insert("map", "sensor", 20, x(2)).status, InsertStatus::accepted);
  EXPECT_EQ(next.wait_for(25ms), std::future_status::timeout);
  ASSERT_EQ(writer->insert("odom", "sensor", 30, x(3)).status, InsertStatus::accepted);
  EXPECT_EQ(next.wait_for(1s), std::future_status::ready);
  ASSERT_EQ(next.get(), Status::ok);
  EXPECT_GT(current.revision, registered.revision);

  const auto reparented = current;
  writer->reset();
  EXPECT_EQ(buffer.waitForGraphChange(reparented, current), Status::ok);
  EXPECT_GT(current.revision, reparented.revision);
  EXPECT_EQ(buffer.waitForGraphChange(current, current, 20ms), Status::timeout);
  const auto before_stop = current;
  auto shutdown = std::async(std::launch::async, [&] {
      return buffer.waitForGraphChange(before_stop, current, 2s);
    });
  EXPECT_EQ(shutdown.wait_for(15ms), std::future_status::timeout);
  writer.reset();
  EXPECT_EQ(shutdown.wait_for(1s), std::future_status::ready);
  EXPECT_EQ(shutdown.get(), Status::stopped);
  EXPECT_EQ(buffer.waitForGraphChange(before_stop, current), Status::stopped);

  writer = std::make_unique<GraphWriter>(config.writer);
  ASSERT_EQ(buffer.waitForGraphChange(before_stop, current), Status::ok);
  EXPECT_NE(current.instance, before_stop.instance);
}

TEST_P(GraphChangeWait, WakesForRequestCancellationAndBufferClose)
{
  Config config;
  config.reader.use_futex_waitv = GetParam();
  GraphWriter writer(config.writer);
  Buffer buffer(config.reader);
  Buffer::GraphVersion version, output;
  ASSERT_EQ(buffer.waitForGraphChange({}, version), Status::ok);

  Cancellation cancellation;
  auto waiting = std::async(std::launch::async, [&] {
      return buffer.waitForGraphChange(version, output, 2s, &cancellation);
    });
  EXPECT_EQ(waiting.wait_for(15ms), std::future_status::timeout);
  cancellation.cancel();
  EXPECT_EQ(waiting.wait_for(1s), std::future_status::ready);
  EXPECT_EQ(waiting.get(), Status::cancelled);

  auto closing = std::async(std::launch::async, [&] {
      return buffer.waitForGraphChange(version, output, 2s);
    });
  EXPECT_EQ(closing.wait_for(15ms), std::future_status::timeout);
  buffer.close();
  EXPECT_EQ(closing.wait_for(1s), std::future_status::ready);
  EXPECT_EQ(closing.get(), Status::stopped);
  EXPECT_EQ(output.instance, 0U);
}

INSTANTIATE_TEST_SUITE_P(WaitModes, GraphChangeWait, testing::Bool());

class CloseWaitingBuffer : public testing::TestWithParam<bool> {};

TEST_P(CloseWaitingBuffer, WakesAllWaitersAndLeavesOtherClientsUsable)
{
  Config config, absent;
  config.reader.use_futex_waitv = absent.reader.use_futex_waitv = GetParam();
  GraphWriter writer(config.writer);
  ASSERT_EQ(writer.insert("map", "sensor", 10, x(1)).status, InsertStatus::accepted);
  Buffer buffer(config.reader), other_client(config.reader), undiscovered(absent.reader);

  auto future_sample = std::async(std::launch::async, [&] {
      return buffer.lookupTransform("map", "sensor", 20, 3s);
    });
  auto unknown_frame = std::async(std::launch::async, [&] {
      return buffer.lookupTransform("map", "unknown", 0, 3s);
    });
  auto advanced = std::async(std::launch::async, [&] {
      return buffer.lookupTransform("sensor", 20, "sensor", 10, "map", 3s);
    });
  auto discovery = std::async(std::launch::async, [&] {
      return undiscovered.lookupTransform("map", "sensor", 20, 3s);
    });
  for (auto * request : {&future_sample, &unknown_frame, &advanced, &discovery}) {
    EXPECT_EQ(request->wait_for(20ms), std::future_status::timeout);
  }
  buffer.close();
  buffer.close();
  undiscovered.close();
  for (auto * request : {&future_sample, &unknown_frame, &advanced, &discovery}) {
    EXPECT_EQ(request->wait_for(1s), std::future_status::ready);
    EXPECT_EQ(request->get().status, Status::stopped);
  }
  EXPECT_EQ(buffer.lookupTransform("map", "sensor", 10).status, Status::stopped);
  EXPECT_TRUE(other_client.lookupTransform("map", "sensor", 10));
}

INSTANTIATE_TEST_SUITE_P(WaitModes, CloseWaitingBuffer, testing::Bool());

TEST(Buffer, VelocityAtAnOffsetInRotatedReferenceAxes)
{
  Config config;
  GraphWriter writer(config.writer);
  Buffer buffer(config.reader);
  const Eigen::Vector3d z = Eigen::Vector3d::UnitZ();
  const auto rot = [&](double radians) {return Eigen::Quaterniond(Eigen::AngleAxisd(radians, z));};
  for (const int seconds : {1, 2, 3}) {
    writer.insert("map", "sensor", seconds * 1000000000LL, {rot(seconds - 1), {2, 0, 0}});
  }
  writer.insert("map", "reference", 0, {rot(std::acos(0.0)), {1, 3, 0}}, true);
  const auto origin = buffer.lookupVelocity("sensor", "map", "reference", {0, 0, 0},
      "sensor", 2000000000LL, 2s);
  ASSERT_TRUE(origin);
  EXPECT_TRUE(origin.linear.isZero(1e-12));
  EXPECT_TRUE(origin.angular.isApprox(z, 1e-12));
  const auto offset = buffer.lookupVelocity("sensor", "map", "reference", {1, 0, 0},
      "sensor", 2000000000LL, 2s);
  ASSERT_TRUE(offset);
  EXPECT_TRUE(offset.linear.isApprox(Eigen::Vector3d(std::cos(1.0), std::sin(1.0), 0.0), 1e-12));
}

TEST(Buffer, ReportsPageRoundedSharedMemoryReservations)
{
  Config config;
  config.writer.capacities.emplace("mount", 1024);
  config.writer.preallocate_configured = true;
  GraphWriter writer(config.writer);
  Buffer reader(config.reader);
  Buffer::BufferInfo info;
  const auto page = static_cast<std::size_t>(sysconf(_SC_PAGESIZE));
  const auto round = [&](std::size_t size) {return (size + page - 1) / page * page;};
  const auto base = page + round(registry_size(config.writer.max_frames));
  EXPECT_EQ(writer.stats().reserved_bytes, base + round(ring_size(1024)));
  ASSERT_EQ(reader.bufferInfo(info), Status::ok);
  EXPECT_EQ(info.published_ring_bytes, 0U);
  EXPECT_EQ(info.reserved_shm_bytes, writer.stats().reserved_bytes);
  ASSERT_EQ(writer.insert("map", "mount", 0, x(1), true).status, InsertStatus::accepted);
  EXPECT_EQ(writer.stats().reserved_bytes, base + page);
  ASSERT_EQ(writer.insert("mount", "sensor", 10, x(1)).status, InsertStatus::accepted);
  EXPECT_EQ(writer.stats().reserved_bytes, base + page + round(ring_size(1024)));
  ASSERT_EQ(reader.bufferInfo(info), Status::ok);
  EXPECT_EQ(info.reserved_shm_bytes, writer.stats().reserved_bytes);
}

TEST(Buffer, PacksStaticRingsAndSharesReadOnlyPageMappings)
{
  const auto page = static_cast<std::size_t>(sysconf(_SC_PAGESIZE));
  const auto count = page / ring_size(1) + 1U;
  Config config;
  config.writer.max_frames = count + 1U;
  GraphWriter writer(config.writer);
  Buffer reader(config.reader), other(config.reader);
  const auto baseline = writer.stats().reserved_bytes;
  for (std::size_t i = 0; i < count; ++i) {
    const auto parent = i == 1 ? "static_0" : "root";
    const auto child = "static_" + std::to_string(i);
    ASSERT_EQ(writer.insert(parent, child, 1, x(i + 1), true).status, InsertStatus::accepted);
    const auto pose = reader.lookupTransform("root", child, 100);
    ASSERT_TRUE(pose);
    EXPECT_DOUBLE_EQ(pose.pose.translation.x(), i == 1 ? 3 : i + 1);
  }
  EXPECT_EQ(reader_ring_mappings(writer, "_static_"), 2U);
  EXPECT_EQ(reader_ring_mappings(writer), 0U);
  ASSERT_EQ(other.prepare(other.getFrameId("root"), other.getFrameId("static_1")), Status::ok);
  EXPECT_EQ(reader_ring_mappings(writer, "_static_"), 2U);
  Buffer::BufferInfo info;
  ASSERT_EQ(reader.bufferInfo(info), Status::ok);
  EXPECT_EQ(info.static_frames, count);
  EXPECT_EQ(info.published_ring_bytes, count * ring_size(1));
  EXPECT_EQ(info.reserved_shm_bytes, baseline + 2U * page);
  EXPECT_EQ(writer.stats().reserved_bytes, info.reserved_shm_bytes);

  const auto revision = writer.graph().revision;
  ASSERT_EQ(writer.insert("root", "static_0", 2, x(10), true).status, InsertStatus::accepted);
  EXPECT_EQ(writer.graph().revision, revision);
  EXPECT_DOUBLE_EQ(other.lookupTransform("root", "static_1", 100).pose.translation.x(), 12);
  writer.reset();
  const auto retained = other.lookupTransform("root", "static_1", 100);
  ASSERT_TRUE(retained);
  EXPECT_DOUBLE_EQ(retained.pose.translation.x(), 12);
}

TEST(Buffer, PreparesConnectedPairsBeyondAutomaticCacheCapacity)
{
  Config config;
  config.writer.max_frames = 256;
  GraphWriter writer(config.writer);
  Buffer reader(config.reader);
  for (int i = 1; i <= 192; ++i) {
    ASSERT_EQ(writer.insert("map", "sensor_" + std::to_string(i), 1, x(i), true).status,
      InsertStatus::accepted);
  }
  ASSERT_EQ(writer.insert("other", "isolated", 1, x(1), true).status, InsertStatus::accepted);
  const auto root = reader.getFrameId("map");
  std::vector<FrameHandle> frames{root};
  for (int i = 1; i <= 192; ++i) {
    frames.push_back(reader.getFrameId("sensor_" + std::to_string(i)));
  }
  // With the old low-bit hash these pairs all probed the same four slots.
  for (int i = 0; i < 17; ++i) {
    ASSERT_EQ(reader.prepare(frames[i + 3], frames[i]), Status::ok) << i;
    EXPECT_DOUBLE_EQ(reader.lookupTransform(frames[i + 3], frames[i], 1).pose.translation.x(), -3);
  }
  for (std::size_t i = 1; i < frames.size(); ++i) {
    ASSERT_EQ(reader.prepare(root, frames[i]), Status::ok) << i;
  }
  const auto other = reader.getFrameId("other");
  EXPECT_EQ(reader.prepare(root, other), Status::disconnected);
  ASSERT_EQ(writer.insert("map", "extra", 1, x(1), true).status, InsertStatus::accepted);
  for (std::size_t i = 1; i < frames.size(); ++i) {
    const auto result = reader.lookupTransform(root, frames[i], 1);
    ASSERT_TRUE(result);
    EXPECT_DOUBLE_EQ(result.pose.translation.x(), i);
  }
  ASSERT_EQ(writer.insert("other", "sensor_192", 2, x(4), true).status, InsertStatus::accepted);
  EXPECT_EQ(reader.prepare(root, frames.back()), Status::disconnected);
  ASSERT_EQ(reader.prepare(other, frames.back()), Status::ok);
  EXPECT_DOUBLE_EQ(reader.lookupTransform(other, frames.back(), 2).pose.translation.x(), 4);
}

TEST(Buffer, ImportsExistingFrameChangesSkippedAcrossSeveralRevisions)
{
  Config config;
  GraphWriter writer(config.writer);
  Buffer reader(config.reader);
  ASSERT_EQ(writer.insert("root", "sensor", 1, x(2), true).status, InsertStatus::accepted);
  const auto sensor = reader.getFrameId("sensor");
  const auto root = reader.getFrameId("root");
  ASSERT_EQ(reader.prepare(root, sensor), Status::ok);

  ASSERT_EQ(writer.insert("root", "added", 1, x(5), true).status, InsertStatus::accepted);
  EXPECT_DOUBLE_EQ(reader.lookupTransform("root", "added", 100).pose.translation.x(), 5);
  EXPECT_DOUBLE_EQ(reader.lookupTransform(root, sensor, 100).pose.translation.x(), 2);

  ASSERT_EQ(writer.insert("world", "root", 1, x(10), true).status, InsertStatus::accepted);
  ASSERT_EQ(writer.insert("world", "extra", 1, x(4), true).status, InsertStatus::accepted);
  const auto attached = reader.lookupTransform("world", "sensor", 100);
  ASSERT_TRUE(attached);
  EXPECT_DOUBLE_EQ(attached.pose.translation.x(), 12);

  ASSERT_EQ(writer.insert("world", "sensor", 2, x(3), true).status, InsertStatus::accepted);
  ASSERT_EQ(writer.insert("world", "tail", 1, x(1), true).status, InsertStatus::accepted);
  const auto reparented = reader.lookupTransform("world", "sensor", 100);
  ASSERT_TRUE(reparented);
  EXPECT_DOUBLE_EQ(reparented.pose.translation.x(), 3);
}

TEST(Buffer, MatchingHandlesShareRingMappingsAndCloseIndependently)
{
  Config config;
  GraphWriter writer(config.writer);
  ASSERT_EQ(writer.insert("map", "sensor", 10, x(1)).status, InsertStatus::accepted);
  Buffer first(config.reader), second(config.reader);
  auto different_options = config.reader;
  ++different_options.max_depth;
  Buffer different(different_options);

  EXPECT_EQ(reader_ring_mappings(writer), 0U);
  ASSERT_TRUE(first.lookupTransform("map", "sensor", 10));
  EXPECT_EQ(reader_ring_mappings(writer), 1U);
  ASSERT_TRUE(second.lookupTransform("map", "sensor", 10));
  EXPECT_EQ(reader_ring_mappings(writer), 1U);
  ASSERT_TRUE(different.lookupTransform("map", "sensor", 10));
  EXPECT_EQ(reader_ring_mappings(writer), 2U);

  auto left_wait = std::async(std::launch::async, [&] {
      return first.lookupTransform("map", "sensor", 20, 2s);
    });
  auto right_wait = std::async(std::launch::async, [&] {
      return second.lookupTransform("map", "sensor", 20, 2s);
    });
  first.close();
  EXPECT_EQ(left_wait.get().status, Status::stopped);
  EXPECT_EQ(right_wait.wait_for(20ms), std::future_status::timeout);
  ASSERT_EQ(writer.insert("map", "sensor", 20, x(2)).status, InsertStatus::accepted);
  EXPECT_EQ(right_wait.get().status, Status::ok);

  second.clearCache();
  EXPECT_EQ(reader_ring_mappings(writer), 1U);
  EXPECT_TRUE(second.lookupTransform("map", "sensor", 20));
  EXPECT_EQ(reader_ring_mappings(writer), 2U);
}

TEST(Buffer, ClearingSharedCacheReleasesAllReaderSlotsButKeepsLiveObservations)
{
  Config config;
  GraphWriter writer(config.writer);
  ASSERT_EQ(writer.insert("map", "sensor", 10, x(1)).status, InsertStatus::accepted);
  Buffer first(config.reader), second(config.reader);
  ASSERT_TRUE(first.lookupTransform("map", "sensor", 10));
  auto pending = std::async(std::launch::async, [&] {
      return second.observeLookup("map", "sensor", 20);
    }).get();
  ASSERT_TRUE(pending.retryable);
  ASSERT_TRUE(pending.snapshot);
  ASSERT_TRUE(first.lookupTransform("map", "sensor", 10));
  EXPECT_EQ(reader_ring_mappings(writer), 1U);

  first.clearCache();
  EXPECT_EQ(reader_ring_mappings(writer), 1U);
  pending.snapshot.reset();
  EXPECT_EQ(reader_ring_mappings(writer), 0U);
  EXPECT_EQ(reader_ring_mappings(writer, "_registry"), 0U);
  EXPECT_TRUE(second.lookupTransform("map", "sensor", 10));
}

TEST(Buffer, PrivateBackendKeepsItsOwnRingMappingAndCacheInvalidation)
{
  Config config;
  GraphWriter writer(config.writer);
  ASSERT_EQ(writer.insert("map", "sensor", 10, x(1)).status, InsertStatus::accepted);
  Buffer shared(config.reader), shared_peer(config.reader);
  auto private_options = config.reader;
  private_options.use_shared_backend = false;
  Buffer isolated(private_options), isolated_peer(private_options);

  ASSERT_TRUE(shared.lookupTransform("map", "sensor", 10));
  ASSERT_TRUE(isolated.lookupTransform("map", "sensor", 10));
  ASSERT_TRUE(isolated_peer.lookupTransform("map", "sensor", 10));
  EXPECT_EQ(reader_ring_mappings(writer), 3U);

  shared.clearCache();
  EXPECT_EQ(reader_ring_mappings(writer), 2U);
  ASSERT_TRUE(isolated.lookupTransform("map", "sensor", 10));
  ASSERT_TRUE(isolated_peer.lookupTransform("map", "sensor", 10));
  EXPECT_EQ(reader_ring_mappings(writer), 2U);
  ASSERT_TRUE(shared_peer.lookupTransform("map", "sensor", 10));
  EXPECT_EQ(reader_ring_mappings(writer), 3U);

  isolated.clearCache();
  EXPECT_EQ(reader_ring_mappings(writer), 2U);
  ASSERT_TRUE(isolated_peer.lookupTransform("map", "sensor", 10));
  ASSERT_TRUE(shared.lookupTransform("map", "sensor", 10));
  EXPECT_EQ(reader_ring_mappings(writer), 2U);

  ASSERT_EQ(writer.insert("map", "sensor", 20, x(2)).status, InsertStatus::accepted);
  const auto result = isolated.lookupTransform("map", "sensor", 20);
  ASSERT_TRUE(result);
  EXPECT_DOUBLE_EQ(result.pose.translation.x(), 2);
  EXPECT_EQ(reader_ring_mappings(writer), 3U);
}
