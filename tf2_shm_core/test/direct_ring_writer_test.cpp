// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <csignal>
#include <csignal>
#include <algorithm>
#include <future>
#include <system_error>
#include <thread>

#include "tf2_shm_core/buffer.hpp"
#include "tf2_shm_core/direct_ring_writer.hpp"

#include "../src/direct_internal.hpp"

using namespace tf2_shm;
using namespace std::chrono_literals;

namespace
{
struct Config
{
  WriterOptions owner;
  BufferOptions reader;

  Config()
  {
    owner.shm_namespace = "direct_" + std::to_string(getpid()) + "_" +
      std::to_string(monotonic_now_ns());
    owner.direct_writers = {{"odom", "map"}, {"base", "odom"}};
    owner.default_capacity = 8;
    owner.max_frames = 16;
    reader.shm_namespace = owner.shm_namespace;
  }
};

Pose x(double value)
{
  return {Eigen::Quaterniond::Identity(), Eigen::Vector3d(value, 0, 0)};
}

class DirectRingWriterWait : public testing::TestWithParam<bool> {};
}  // namespace

TEST_P(DirectRingWriterWait, ConfiguredEmptyEdgesWakeForTheirFirstSamples)
{
  Config config;
  config.reader.use_futex_waitv = GetParam();
  GraphWriter owner(config.owner);
  const auto revision = owner.graph().revision;
  Buffer buffer(config.reader);
  Buffer::BufferInfo info;
  ASSERT_EQ(buffer.bufferInfo(info), Status::ok);
  EXPECT_EQ(info.dynamic_frames, 2U);
  EXPECT_EQ(info.reserved_shm_bytes, owner.stats().reserved_bytes);
  EXPECT_EQ(buffer.lookupTransform("map", "base", 10).status, Status::empty);
  EXPECT_THROW(DirectRingWriter(config.owner, "map", "base"), std::invalid_argument);
  EXPECT_EQ(owner.insert("another_parent", "odom", 10, x(100)).status, InsertStatus::delegated);
  EXPECT_EQ(owner.insert("map", "odom", 10, x(100), true).status, InsertStatus::conflict);

  DirectRingWriter odom(config.owner, "map", "odom");
  DirectRingWriter base(config.owner, "odom", "base");
  EXPECT_THROW(DirectRingWriter(config.owner, "map", "odom"), std::system_error);
  auto pending = std::async(std::launch::async, [&] {
      return buffer.lookupTransform("map", "base", 10, 1s);
    });
  EXPECT_EQ(pending.wait_for(10ms), std::future_status::timeout);
  auto first = std::async(std::launch::async, [&] {return odom.insert(10, x(2));});
  EXPECT_EQ(base.insert(10, x(3)), InsertStatus::accepted);
  EXPECT_EQ(first.get(), InsertStatus::accepted);
  const auto found = pending.get();
  ASSERT_EQ(found.status, Status::ok);
  EXPECT_DOUBLE_EQ(found.pose.translation.x(), 5);
  EXPECT_EQ(owner.graph().revision, revision);
  EXPECT_EQ(base.insert(10, x(3)), InsertStatus::duplicate);
  EXPECT_EQ(base.insert(10, x(4)), InsertStatus::conflict);
  EXPECT_EQ(base.insert(9, x(4)), InsertStatus::older);
  EXPECT_EQ(base.insert(11, {Eigen::Quaterniond(0, 0, 0, 0), {0, 0, 0}}), InsertStatus::invalid);
  ASSERT_EQ(owner.insert("base", "sensor", 10, x(1)).status, InsertStatus::accepted);
  EXPECT_EQ(owner.insert("odom", "sensor", 11, x(1)).status, InsertStatus::accepted);
  EXPECT_DOUBLE_EQ(buffer.lookupTransform("odom", "sensor", 11).pose.translation.x(), 1);
}

INSTANTIATE_TEST_SUITE_P(WaitModes, DirectRingWriterWait, testing::Bool());

TEST(DirectRingWriter, ValidatesStartupReservations)
{
  Config config;
  config.owner.direct_writers.emplace("map", "base");
  EXPECT_THROW(GraphWriter{config.owner}, std::invalid_argument);
  config.owner.direct_writers.erase("map");
  config.owner.max_frames = 2;
  EXPECT_THROW(GraphWriter{config.owner}, std::invalid_argument);
  config.owner.max_frames = 16;
  config.owner.capacities.emplace("odom", 32);
  config.owner.preallocate_configured = true;  // A delegated override is counted once.
  {
    GraphWriter owner(config.owner);
    config.owner.max_shm_bytes = owner.stats().reserved_bytes;
  }
  {GraphWriter owner(config.owner);}
  --config.owner.max_shm_bytes;
  EXPECT_THROW(GraphWriter{config.owner}, std::invalid_argument);
}

TEST(DirectRingWriter, ResetUnderLoadAndRestart)
{
  Config config;
  Buffer buffer(config.reader);
  auto owner = std::make_unique<GraphWriter>(config.owner);
  DirectRingWriter writer(config.owner, "map", "odom");
  ASSERT_EQ(owner->insert("map", "mount", 1, x(7), true).status, InsertStatus::accepted);
  ASSERT_EQ(writer.insert(100, x(9)), InsertStatus::accepted);
  std::promise<InsertStatus> started;
  std::atomic<bool> stop{false};
  auto writing = std::async(std::launch::async, [&] {
      started.set_value(writer.insert(101, x(5)));
      for (Timestamp time = 102; time < 1000000 && !stop.load(); ++time) {
        const auto status = writer.insert(time, x(5));
        if (status != InsertStatus::busy && status != InsertStatus::accepted) {return status;}
      }
      return InsertStatus::accepted;
    });
  EXPECT_EQ(started.get_future().get(), InsertStatus::accepted);
  for (int i = 0; i < 10; ++i) {owner->reset();}
  stop.store(true);
  EXPECT_EQ(writing.get(), InsertStatus::accepted);
  owner->reset();
  EXPECT_EQ(buffer.lookupTransform("map", "odom", 0).status, Status::empty);
  EXPECT_EQ(buffer.lookupTransform("map", "mount", 1).status, Status::ok);
  EXPECT_EQ(writer.insert(1, x(12)), InsertStatus::accepted);
  owner.reset();
  EXPECT_EQ(writer.insert(2, x(13)), InsertStatus::listener_unavailable);
  owner = std::make_unique<GraphWriter>(config.owner);
  EXPECT_EQ(writer.insert(2, x(13)), InsertStatus::stale_handle);
  DirectRingWriter next(config.owner, "map", "odom");
  EXPECT_EQ(next.insert(1, x(15)), InsertStatus::accepted);
  EXPECT_DOUBLE_EQ(buffer.lookupTransform("map", "odom", 1).pose.translation.x(), 15);
}

TEST(DirectRingWriter, RecoversAProcessThatDiesDuringAppend)
{
  for (const std::uint32_t capacity : {1U, 4U}) {
    Config config;
    config.owner.default_capacity = capacity;
    GraphWriter owner(config.owner);
    const auto graph = owner.graph();
    const auto frame = std::find_if(graph.frames.begin(), graph.frames.end(),
        [](const auto & candidate) {return candidate.name == "odom";});
    ASSERT_NE(frame, graph.frames.end());
    const auto child = fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
      DirectRingWriter direct(config.owner, "map", "odom");
      for (Timestamp stamp = 1; stamp <= capacity; ++stamp) {
        if (direct.insert(stamp, x(stamp)) != InsertStatus::accepted) {_exit(2);}
      }
      auto ring = SharedMemory::open_writer(frame->shm_name, frame->shm_size);
      auto * metadata = reinterpret_cast<SampleMetadata *>(
        static_cast<std::byte *>(ring.writable()) + sizeof(RingHeader));
      auto controls = detail::DirectControls::open("/" + graph.instance_id, config.owner.max_frames);
      for (std::uint32_t i = 0; i < controls.count(); ++i) {
        if (controls.entries()[i].child == frame->id) {
          controls.entries()[i].state.store(detail::DirectGate::writing);
          break;
        }
      }
      // Simulate the writer dying after marking the next slot busy.
      metadata[(capacity + 1U) & (capacity - 1U)].version.store((capacity + 1U) * 2U + 1U);
      _exit(0);
    }
    int status{};
    ASSERT_EQ(waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFEXITED(status));
    ASSERT_EQ(WEXITSTATUS(status), 0);
    Buffer buffer(config.reader);
    DirectRingWriter next(config.owner, "map", "odom");
    const auto latest = buffer.lookupTransform("map", "odom", 0);
    if (capacity == 1) {
      EXPECT_EQ(latest.status, Status::empty);
    } else {
      ASSERT_EQ(latest.status, Status::ok);
      EXPECT_EQ(latest.timestamp, capacity);
      EXPECT_EQ(buffer.lookupTransform("map", "odom", 1).status, Status::past);
    }
    EXPECT_EQ(next.insert(capacity + 1, x(15)), InsertStatus::accepted);
    EXPECT_DOUBLE_EQ(buffer.lookupTransform("map", "odom", 0).pose.translation.x(), 15);
  }
}

TEST(DirectRingWriter, ResetTakesAnUndrainableInstanceOffline)
{
  Config config;
  config.owner.liveness_lease = 50ms;
  GraphWriter owner(config.owner);
  DirectRingWriter writer(config.owner, "map", "odom");
  const auto graph = owner.graph();
  auto controls = detail::DirectControls::open("/" + graph.instance_id, config.owner.max_frames);
  const auto odom = std::find_if(graph.frames.begin(), graph.frames.end(),
      [](const auto & frame) {return frame.name == "odom";});
  ASSERT_NE(odom, graph.frames.end());
  for (std::uint32_t i = 0; i < controls.count(); ++i) {
    if (controls.entries()[i].child == odom->id) {
      controls.entries()[i].state.store(detail::DirectGate::writing);
    }
  }
  EXPECT_THROW(owner.reset(), std::system_error);
  // Renewing the heartbeat does not bring an explicitly stopped instance back online.
  owner.heartbeat();
  EXPECT_EQ(writer.insert(1, x(1)), InsertStatus::listener_unavailable);
  Buffer buffer(config.reader);
  EXPECT_EQ(buffer.lookupTransform("map", "odom", 0).status, Status::listener_unavailable);
}

TEST(DirectRingWriter, ReattachesAfterOwnerCrashWithAnOldClaimStillOpen)
{
  Config config;
  config.owner.liveness_lease = 200ms;
  int ready[2];
  ASSERT_EQ(pipe(ready), 0);
  const auto process = fork();
  ASSERT_GE(process, 0);
  if (process == 0) {
    close(ready[0]);
    GraphWriter owner(config.owner);
    if (write(ready[1], "x", 1) != 1) {_exit(2);}
    for (int i = 0; i < 100; ++i) {
      owner.heartbeat();
      std::this_thread::sleep_for(10ms);
    }
    _exit(3);
  }
  close(ready[1]);
  char byte{};
  const auto signalled = read(ready[0], &byte, 1);
  close(ready[0]);
  std::unique_ptr<DirectRingWriter> old;
  if (signalled == 1) {
    EXPECT_NO_THROW(old = std::make_unique<DirectRingWriter>(config.owner, "map", "odom"));
  }
  EXPECT_EQ(kill(process, SIGKILL), 0);
  int status{};
  ASSERT_EQ(waitpid(process, &status, 0), process);
  ASSERT_TRUE(WIFSIGNALED(status));
  ASSERT_TRUE(old);
  std::this_thread::sleep_for(config.owner.liveness_lease + 5ms);
  EXPECT_EQ(old->insert(1, x(1)), InsertStatus::listener_unavailable);

  GraphWriter replacement(config.owner);
  EXPECT_EQ(old->insert(1, x(1)), InsertStatus::stale_handle);
  DirectRingWriter next(config.owner, "map", "odom");
  EXPECT_EQ(next.insert(1, x(2)), InsertStatus::accepted);
  Buffer buffer(config.reader);
  EXPECT_DOUBLE_EQ(buffer.lookupTransform("map", "odom", 1).pose.translation.x(), 2);
}
