// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <future>
#include <limits>
#include <thread>

#include "shm_tf_core/buffer.hpp"
#include "shm_tf_core/direct_ring_writer.hpp"
#include "shm_tf_core/transform_writer.hpp"

namespace
{
using namespace shm_tf;
using namespace std::chrono_literals;

struct Config
{
  WriterOptions owner;
  BufferOptions reader;
  Config()
  {
    owner.shm_namespace = "dynamic_" + std::to_string(getpid()) + "_" +
      std::to_string(monotonic_now_ns());
    owner.default_capacity = 8;
    owner.max_frames = 128;
    owner.transform_writers["camera"] = {{"tag_", "camera/obj_"}, 64, 4, 2};
    reader.shm_namespace = owner.shm_namespace;
  }
};

bool drained(GraphWriter & graph)
{
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  do {
    bool empty = true;
    for (const auto & queue : graph.queue_stats()) {empty &= queue.depth == 0;}
    if (empty) {return true;}
    std::this_thread::sleep_for(1ms);
  } while (std::chrono::steady_clock::now() < deadline);
  return false;
}

TEST(TransformWriter, ValidatesAllReservationsBeforeStarting)
{
  Config c;
  for (const auto & prefix : {"", "/", "/invalid", "tag_", "tag_42", "ta"}) {
    c.owner.transform_writers["other"] = {{prefix}};
    EXPECT_THROW(GraphWriter{c.owner}, std::invalid_argument);
  }
  c.owner.transform_writers.erase("other");
  c.owner.direct_writers["tag_2"] = "cam";
  EXPECT_THROW(GraphWriter{c.owner}, std::invalid_argument);
  c.owner.direct_writers.clear();
  c.owner.transform_writers["camera"].queue_capacity = 3;
  EXPECT_THROW(GraphWriter{c.owner}, std::invalid_argument);
  c.owner.transform_writers.clear();
  GraphWriter plain(c.owner);
  EXPECT_TRUE(plain.queue_stats().empty());
}

TEST(TransformWriter, RejectsInvalidInputAndPublishesUnitQuaternions)
{
  Config c;
  GraphWriter graph(c.owner);
  TransformWriter writer(c.owner, "camera");
  Buffer reader(c.reader);
  Pose pose;
  pose.rotation.w() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(writer.try_enqueue("cam", "tag_1", 1, pose), EnqueueStatus::invalid);
  pose.rotation.w() = 1.1;
  EXPECT_EQ(writer.try_enqueue("cam", "tag_1", 2, pose), EnqueueStatus::invalid);
  pose.rotation.w() = 1.002;
  ASSERT_EQ(writer.try_enqueue("cam", "tag_1", 3, pose), EnqueueStatus::queued);
  const auto result = reader.lookupTransform("cam", "tag_1", 3, 2s);
  ASSERT_TRUE(result);
  EXPECT_DOUBLE_EQ(result.pose.rotation.norm(), 1.0);
}

TEST(TransformWriter, RoutesByChildAndRetainsHistoricalParents)
{
  Config c;
  c.owner.direct_writers.emplace("base", "odom");
  c.owner.transform_writers["second"] = {{"box_"}};
  c.owner.capacities["camera/obj_3"] = 16;
  c.owner.preallocate_configured = true;
  GraphWriter graph(c.owner);
  Buffer reader(c.reader);
  TransformWriter camera(c.owner, "camera");
  EXPECT_THROW((TransformWriter{c.owner, "camera"}), std::system_error);
  EXPECT_THROW((TransformWriter{c.owner, "../x"}), std::invalid_argument);
  EXPECT_TRUE(graph.is_delegated("tag_42"));
  EXPECT_EQ(graph.insert("front", "tag_42", 1, {}).status, InsertStatus::delegated);
  EXPECT_FALSE(reader.getFrameId("tag_42"));
  EXPECT_EQ(graph.insert("tag_42", "label", 1, {}).status, InsertStatus::accepted);
  EXPECT_EQ(graph.insert("front", "tag_42", 1, {}, true).status, InsertStatus::conflict);
  EXPECT_TRUE(graph.is_delegated("tag_42"));
  ASSERT_EQ(camera.try_enqueue_batch({
      {"front", "tag_42", 10, {}, false}, {"rear", "tag_42", 20, {}, false},
      {"rear", "camera/obj_3", 1, {}, false}, {"rear", "tag_99", 30, {}, false},
      {"rear", "base", 10, {}, false}, {"rear", "box_2", 10, {}, false},
      {"rear", "unreserved", 10, {}, false}}), EnqueueStatus::queued);
  ASSERT_TRUE(drained(graph));
  EXPECT_EQ(reader.lookupTransform("front", "tag_42", 10).status, Status::ok);
  EXPECT_EQ(reader.lookupTransform("rear", "tag_42", 20).status, Status::ok);
  EXPECT_FALSE(reader.getFrameId("tag_99"));
  EXPECT_FALSE(reader.getFrameId("box_2"));
  EXPECT_FALSE(reader.getFrameId("unreserved"));
  Buffer::FrameHistory h;
  ASSERT_EQ(reader.frameHistory("tag_42", h), Status::ok);
  EXPECT_EQ(h.frame.capacity, 4U);
  ASSERT_EQ(reader.frameHistory("camera/obj_3", h), Status::ok);
  EXPECT_EQ(h.frame.capacity, 16U);
  const auto stats = graph.queue_stats().at(0);
  EXPECT_EQ(stats.children, 2U);
  EXPECT_EQ(stats.accepted, 3U);
  EXPECT_EQ(stats.rejected, 4U);
  EXPECT_EQ(stats.high_water, 7U);
  DirectRingWriter direct(c.owner, "odom", "base");
  EXPECT_EQ(direct.insert(5, {}), InsertStatus::accepted);
}

TEST(TransformWriter, BudgetsQueuePagesAndRejectsPartialSubmissions)
{
  Config c;
  {
    GraphWriter graph(c.owner);
    Buffer reader(c.reader);
    Buffer::BufferInfo info;
    ASSERT_EQ(reader.bufferInfo(info), Status::ok);
    EXPECT_EQ(info.reserved_shm_bytes, graph.stats().reserved_bytes);
    c.owner.max_shm_bytes = info.reserved_shm_bytes - 1;
  }
  EXPECT_THROW(GraphWriter{c.owner}, std::invalid_argument);
  ++c.owner.max_shm_bytes;
  GraphWriter graph(c.owner);
  TransformWriter writer(c.owner, "camera");
  EXPECT_EQ(writer.try_enqueue_batch({{"a", "tag_1", 1, {}, false}, {"b", "b", 2, {}, true}}),
    EnqueueStatus::invalid);
  EXPECT_EQ(writer.try_enqueue("cam", std::string(256, 'x'), 3, {}), EnqueueStatus::invalid);
  EXPECT_EQ(graph.queue_stats().front().submitted, 0U);
  EXPECT_EQ(writer.try_enqueue("cam", "tag_1", 1, {}), EnqueueStatus::queued);
  ASSERT_TRUE(drained(graph));
  EXPECT_EQ(graph.stats().shm_budget_rejected, 1U);
  EXPECT_EQ(graph.queue_stats().front().refused, 3U);
}

TEST(TransformWriter, MixedBatchRetainsStaticMountAndRejectsTypeChanges)
{
  Config c;
  c.owner.transform_writers["camera"].queue_capacity = 2;
  GraphWriter owner(c.owner);
  TransformWriter writer(c.owner, "camera");
  Buffer reader(c.reader);
  ASSERT_EQ(writer.try_enqueue_batch({
      {"base", "tag_mount", 0, {}, true}, {"tag_mount", "tag_1", 10, {}, false}}),
    EnqueueStatus::queued);
  ASSERT_TRUE(drained(owner));
  EXPECT_TRUE(reader.lookupTransform("base", "tag_1", 10));
  Buffer::FrameHistory mount;
  ASSERT_EQ(reader.frameHistory("tag_mount", mount), Status::ok);
  EXPECT_TRUE(mount.frame.is_static);
  EXPECT_EQ(mount.frame.capacity, 1U);

  // Reuse both slots in the opposite order and try to change both storage kinds.
  ASSERT_EQ(writer.try_enqueue("base", "tag_mount", 11, {}), EnqueueStatus::queued);
  ASSERT_EQ(writer.try_enqueue_static("base", "tag_1", {}), EnqueueStatus::queued);
  ASSERT_TRUE(drained(owner));
  EXPECT_EQ(owner.queue_stats().front().rejected, 2U);
  EXPECT_TRUE(reader.lookupTransform("base", "tag_1", 10));
  owner.reset();
  EXPECT_FALSE(reader.lookupTransform("base", "tag_1", 10));
  EXPECT_TRUE(reader.lookupTransform("base", "tag_mount", 1000));

  Pose shifted;
  shifted.translation.x() = 0.25;
  ASSERT_EQ(writer.try_enqueue_static("base", "tag_mount", shifted), EnqueueStatus::queued);
  ASSERT_TRUE(drained(owner));
  ASSERT_EQ(writer.try_enqueue_static("base", "tag_mount", shifted), EnqueueStatus::queued);
  ASSERT_TRUE(drained(owner));
  EXPECT_EQ(owner.stats().duplicates, 1U);
  EXPECT_EQ(owner.stats().static_frames, 1U);
  EXPECT_DOUBLE_EQ(reader.lookupTransform("base", "tag_mount", 1).pose.translation.x(), 0.25);
  EXPECT_DOUBLE_EQ(reader.lookupTransform("base", "tag_mount", 500).pose.translation.x(), 0.25);
}

TEST(TransformWriter, RejectsStaticUpdatesOutsideOwnershipOrChildBudget)
{
  Config c;
  c.owner.transform_writers["camera"].max_children = 1;
  GraphWriter owner(c.owner);
  TransformWriter writer(c.owner, "camera");
  ASSERT_EQ(writer.try_enqueue_batch({
      {"base", "unreserved", 0, {}, true}, {"base", "tag_mount", 0, {}, true},
      {"base", "tag_extra", 0, {}, true}}), EnqueueStatus::queued);
  ASSERT_TRUE(drained(owner));
  const auto stats = owner.queue_stats().front();
  EXPECT_EQ(stats.accepted, 1U);
  EXPECT_EQ(stats.rejected, 2U);
  EXPECT_EQ(stats.children, 1U);
  Buffer reader(c.reader);
  EXPECT_TRUE(reader.lookupTransform("base", "tag_mount", 100));
  EXPECT_FALSE(reader.getFrameId("tag_extra"));
  EXPECT_FALSE(reader.getFrameId("unreserved"));
}

TEST(TransformWriter, ResetAndRestartFenceOldHandles)
{
  Config c;
  auto graph = std::make_unique<GraphWriter>(c.owner);
  TransformWriter old(c.owner, "camera");
  Buffer reader(c.reader);
  ASSERT_EQ(old.try_enqueue("front", "tag_1", 100, {}), EnqueueStatus::queued);
  graph->reset();
  ASSERT_TRUE(drained(*graph));
  EXPECT_EQ(old.try_enqueue("front", "tag_1", 1, {}), EnqueueStatus::queued);
  EXPECT_EQ(reader.lookupTransform("front", "tag_1", 1, 1s).status, Status::ok);
  graph.reset();
  EXPECT_EQ(old.try_enqueue("front", "tag_1", 2, {}), EnqueueStatus::listener_unavailable);
  graph = std::make_unique<GraphWriter>(c.owner);
  EXPECT_EQ(old.try_enqueue("front", "tag_1", 3, {}), EnqueueStatus::stale_handle);
  TransformWriter replacement(c.owner, "camera");
  EXPECT_EQ(replacement.try_enqueue("front", "tag_1", 2, {}), EnqueueStatus::queued);
  EXPECT_EQ(reader.lookupTransform("front", "tag_1", 2, 1s).status, Status::ok);
}

TEST(TransformWriter, IndependentProducerExitReleasesClaimAndKeepsCommittedHistory)
{
  Config c;
  int gate[2];
  ASSERT_EQ(pipe(gate), 0);
  const auto pid = fork();
  ASSERT_GE(pid, 0);
  if (!pid) {
    close(gate[1]);
    char go;
    if (read(gate[0], &go, 1) != 1) {_exit(1);}
    TransformWriter writer(c.owner, "camera");
    if (writer.try_enqueue_static("base", "tag_mount", {}) != EnqueueStatus::queued) {_exit(3);}
    _exit(writer.try_enqueue("cam", "tag_1", 1, {}) == EnqueueStatus::queued ? 0 : 2);
  }
  close(gate[0]);
  GraphWriter graph(c.owner);
  ASSERT_EQ(write(gate[1], "x", 1), 1);
  close(gate[1]);
  int status{};
  ASSERT_EQ(waitpid(pid, &status, 0), pid);
  ASSERT_EQ(status, 0);
  TransformWriter next(c.owner, "camera");
  EXPECT_EQ(next.try_enqueue("cam", "tag_1", 2, {}), EnqueueStatus::queued);
  Buffer reader(c.reader);
  EXPECT_EQ(reader.lookupTransform("cam", "tag_1", 2, 1s).status, Status::ok);
  EXPECT_EQ(reader.lookupTransform("cam", "tag_1", 1).status, Status::ok);
  EXPECT_TRUE(reader.lookupTransform("base", "tag_mount", 1000));
}

TEST(TransformWriter, FullQueueRefusesWholeBatchAndWrapsAfterDrain)
{
  Config c;
  c.owner.transform_writers["camera"].queue_capacity = 2;
  const auto pid = fork();
  ASSERT_GE(pid, 0);
  if (!pid) {
    bool ok = false;
    {
      GraphWriter owner(c.owner);
      // Pause the entire owner process so a fast consumer cannot hide backpressure.
      raise(SIGSTOP);
      const auto deadline = std::chrono::steady_clock::now() + 2s;
      while (std::chrono::steady_clock::now() < deadline) {
        const auto row = owner.queue_stats().front();
        if (row.accepted == 3) {
          ok = row.refused >= 3 && row.high_water == 2 && row.depth == 0;
          break;
        }
        std::this_thread::sleep_for(1ms);
      }
    }
    _exit(ok ? 0 : 1);
  }
  int status{};
  ASSERT_EQ(waitpid(pid, &status, WUNTRACED), pid);
  ASSERT_TRUE(WIFSTOPPED(status));
  try {
    TransformWriter writer(c.owner, "camera");
    EXPECT_EQ(writer.try_enqueue("a", "tag_1", 1, {}), EnqueueStatus::queued);
    EXPECT_EQ(writer.try_enqueue_batch({
        {"a", "tag_1", 2, {}, false}, {"a", "tag_1", 3, {}, false}}), EnqueueStatus::full);
    EXPECT_EQ(writer.try_enqueue("a", "tag_1", 2, {}), EnqueueStatus::queued);
    EXPECT_EQ(writer.try_enqueue("a", "tag_1", 3, {}), EnqueueStatus::full);
    kill(pid, SIGCONT);
    Buffer reader(c.reader);
    EXPECT_EQ(reader.lookupTransform("a", "tag_1", 2, 1s).status, Status::ok);
    // The sample becomes visible just before the worker releases its slots.
    auto result = EnqueueStatus::full;
    const auto deadline = std::chrono::steady_clock::now() + 1s;
    while (result == EnqueueStatus::full && std::chrono::steady_clock::now() < deadline) {
      result = writer.try_enqueue("a", "tag_1", 3, {});
    }
    EXPECT_EQ(result, EnqueueStatus::queued);
  } catch (...) {
    kill(pid, SIGCONT);
    waitpid(pid, &status, 0);
    throw;
  }
  ASSERT_EQ(waitpid(pid, &status, 0), pid);
  EXPECT_EQ(status, 0);
}

TEST(TransformWriter, WrappedBatchPreservesHistoryAcrossWorkerDrains)
{
  Config c;
  auto & queue = c.owner.transform_writers.at("camera");
  queue.ring_capacity = 64;
  GraphWriter owner(c.owner);
  TransformWriter writer(c.owner, "camera");
  Buffer reader(c.reader);

  // Offset the next batch by one slot so it crosses both the drain and queue boundaries.
  ASSERT_EQ(writer.try_enqueue_static("base", "tag_mount", {}), EnqueueStatus::queued);
  ASSERT_TRUE(drained(owner));
  std::vector<TransformUpdate> batch;
  for (int i = 1; i <= 64; ++i) {
    Pose pose;
    pose.translation.x() = i;
    batch.push_back({i % 2 ? "tag_mount" : "rear", "tag_1", i, pose, false});
  }
  batch.push_back({"rear", "tag_1", 65, {}, false});
  ASSERT_EQ(writer.try_enqueue_batch(batch), EnqueueStatus::invalid);
  EXPECT_EQ(owner.queue_stats().front().submitted, 1U);
  batch.pop_back();
  ASSERT_EQ(writer.try_enqueue_batch(batch), EnqueueStatus::queued);
  ASSERT_TRUE(drained(owner));
  for (const auto & update : batch) {
    const auto sample = reader.lookupTransform(update.parent, update.child, update.timestamp);
    ASSERT_EQ(sample.status, Status::ok) << update.timestamp;
    EXPECT_DOUBLE_EQ(sample.pose.translation.x(), update.timestamp);
  }
  const auto stats = owner.queue_stats().front();
  EXPECT_EQ(stats.high_water, 64U);
  EXPECT_EQ(stats.refused, 65U);
  EXPECT_EQ(stats.accepted, 65U);
  EXPECT_EQ(stats.rejected, 0U);
}

TEST(TransformWriter, ConcurrentQueuesAndRegularWritesDuringResetAndStop)
{
  Config c;
  c.owner.transform_writers["other"] = {{"obj_"}, 16};
  GraphWriter graph(c.owner);
  auto publish = [&](const char * name, const char * child) {
      TransformWriter writer(c.owner, name);
      for (int i = 1; i <= 5000; ++i) {
        const auto result = writer.try_enqueue("camera", child, i, {});
        EXPECT_TRUE(result == EnqueueStatus::queued || result == EnqueueStatus::busy ||
          result == EnqueueStatus::full);
      }
    };
  auto a = std::async(std::launch::async, publish, "camera", "tag_1");
  auto b = std::async(std::launch::async, publish, "other", "obj_1");
  for (int i = 1; i <= 1000; ++i) {
    EXPECT_EQ(graph.insert("map", "odom", i, {}).status, InsertStatus::accepted);
    if (!(i % 100)) {graph.reset();}
    EXPECT_FALSE(graph.graph().frames.empty());
    EXPECT_GT(graph.stats().accepted, 0U);
  }
  a.get();
  b.get();
  ASSERT_TRUE(drained(graph));
  for (const auto & stats : graph.queue_stats()) {
    EXPECT_EQ(stats.submitted + stats.refused, 5000U);
    EXPECT_EQ(stats.submitted, stats.accepted + stats.stale_epoch);
  }
  auto stopping = std::async(std::launch::async, [&] {graph.stop();});
  graph.stop();
  stopping.get();
}
}  // namespace
