// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Exercise namespace ownership, registry publication, and crash recovery.

#include <gtest/gtest.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <future>
#include <thread>

#include "shm_tf_core/buffer.hpp"

using namespace shm_tf;
using namespace std::chrono_literals;

namespace
{
struct Namespace
{
  WriterOptions writer;
  BufferOptions reader;

  Namespace()
  {
    writer.shm_namespace = "registry_" + std::to_string(getpid()) + "_" +
      std::to_string(monotonic_now_ns());
    writer.max_frames = 16;
    reader.shm_namespace = writer.shm_namespace;
  }
};

Pose x(double translation)
{
  return {Eigen::Quaterniond::Identity(), Eigen::Vector3d(translation, 0, 0)};
}
}  // namespace

TEST(Registry, OwnershipCapacityAndReadOnlyMappings)
{
  Namespace ns;
  ns.writer.max_frames = 3;
  GraphWriter writer(ns.writer);
  EXPECT_THROW(GraphWriter(ns.writer), std::system_error);
  EXPECT_EQ(writer.insert("map", std::string(256, 'x'), 10, x(1)).status, InsertStatus::invalid);
  EXPECT_EQ(writer.insert("", "a", 10, x(1)).status, InsertStatus::invalid);
  EXPECT_EQ(writer.insert("map", "robot/sensor", 10, x(1)).status, InsertStatus::accepted);
  const auto revision = writer.graph().revision;
  EXPECT_EQ(writer.insert("map", "robot/sensor", 11, x(2)).status, InsertStatus::accepted);
  EXPECT_EQ(writer.graph().revision, revision);
  EXPECT_EQ(writer.insert("second_root", "other", 11, x(2)).status, InsertStatus::registry_full);
  EXPECT_EQ(writer.stats().registry_full, 1U);
  EXPECT_EQ(writer.graph().frames.size(), 2U);
  ASSERT_EQ(writer.insert("robot/sensor", "leaf", 11, x(3)).status, InsertStatus::accepted);
  Buffer buffer(ns.reader);
  ASSERT_EQ(buffer.lookupTransform("map", "leaf", 11).status, Status::ok);
  EXPECT_DOUBLE_EQ(buffer.lookupTransform("map", "leaf", 11).pose.translation.x(), 5);
  auto discovery = SharedMemory::open(namespace_base(ns.writer) + "_discovery", sizeof(DiscoveryHeader));
  EXPECT_EQ(mprotect(const_cast<void *>(discovery.data()), sizeof(DiscoveryHeader),
    PROT_READ | PROT_WRITE), -1);
  auto registry = SharedMemory::open("/" + writer.graph().instance_id + "_registry", registry_size(3));
  EXPECT_EQ(mprotect(const_cast<void *>(registry.data()), registry_size(3), PROT_READ | PROT_WRITE), -1);

  Namespace other;
  GraphWriter independent(other.writer);
  independent.insert("map", "leaf", 11, x(42));
  Buffer independent_reader(other.reader);
  EXPECT_DOUBLE_EQ(independent_reader.lookupTransform("map", "leaf", 11).pose.translation.x(), 42);
  EXPECT_EQ(independent_reader.lookupTransform(buffer.getFrameId("map"),
    buffer.getFrameId("leaf"), 11).status, Status::stale_handle);
}

TEST(Registry, ReportsIncompatibleAbiWithoutChangingLookupStatus)
{
  Namespace ns;
  GraphWriter writer(ns.writer);
  auto mapping = SharedMemory::open_writer("/" + writer.graph().instance_id + "_registry",
    registry_size(ns.writer.max_frames));
  auto & registry = *static_cast<RegistryHeader *>(mapping.writable());
  constexpr auto old_abi = registry_abi_version - 1;
  registry.abi = old_abi;

  Buffer reader(ns.reader);
  Buffer::BufferInfo info;
  std::optional<std::uint32_t> incompatible_abi;
  EXPECT_EQ(reader.bufferInfo(info, &incompatible_abi), Status::mapping_error);
  EXPECT_EQ(incompatible_abi, old_abi);
  EXPECT_EQ(reader.bufferInfo(info), Status::mapping_error);
  EXPECT_EQ(reader.lookupTransform("map", "sensor", 0).status, Status::mapping_error);

  registry.magic.store(0);
  EXPECT_EQ(reader.bufferInfo(info, &incompatible_abi), Status::mapping_error);
  EXPECT_FALSE(incompatible_abi);
  registry.abi = registry_abi_version;
  registry.magic.store(registry_magic);
  EXPECT_EQ(reader.bufferInfo(info, &incompatible_abi), Status::ok);
  EXPECT_FALSE(incompatible_abi);
}

TEST(Registry, WakesOnceOnCreationAndReparenting)
{
  Namespace ns;
  GraphWriter writer(ns.writer);
  Buffer reader(ns.reader);
  ASSERT_EQ(writer.insert("map", "sensor", 1, x(1)).status, InsertStatus::accepted);
  const auto id = reader.getFrameId("sensor").id;
  EXPECT_EQ(writer.frame_stats(id).wake_calls, 1U);
  ASSERT_EQ(writer.insert("map", "sensor", 2, x(2)).status, InsertStatus::accepted);
  EXPECT_EQ(writer.frame_stats(id).wake_calls, 2U);
  ASSERT_EQ(writer.insert("odom", "sensor", 3, x(3)).status, InsertStatus::accepted);
  EXPECT_EQ(writer.frame_stats(id).wake_calls, 3U);
  ASSERT_EQ(writer.insert("odom", "sensor", 3, x(3)).status, InsertStatus::duplicate);
  EXPECT_EQ(writer.frame_stats(id).wake_calls, 3U);
}

TEST(Registry, BatchPublishesMixedTopologyOnceAndPreservesInputOrder)
{
  Namespace ns;
  GraphWriter writer(ns.writer);
  Buffer reader(ns.reader);
  Buffer::GraphVersion before, after;
  ASSERT_EQ(reader.waitForGraphChange({}, before), Status::ok);
  EXPECT_TRUE(writer.insert_batch({}).empty());

  const auto initial = writer.insert_batch({
    {"map", "mount", 1, x(1), true},
    {"mount", "sensor", 10, x(2)},
    {"", "broken", 10, x(99)},
    {"mount", "sensor", 20, x(3)},
    {"mount", "aux", 20, x(4)},
  });
  ASSERT_EQ(initial.size(), 5U);
  EXPECT_EQ(initial[2].result.status, InsertStatus::invalid);
  EXPECT_FALSE(initial[2].error);
  EXPECT_FALSE(initial[3].result.topology_changed);
  EXPECT_EQ(initial[3].result.previous, 10);
  ASSERT_EQ(reader.waitForGraphChange(before, after), Status::ok);
  EXPECT_EQ(after.revision, before.revision + 2);
  ASSERT_EQ(reader.lookupTransform("map", "sensor", 10).status, Status::ok);
  EXPECT_DOUBLE_EQ(reader.lookupTransform("map", "sensor", 20).pose.translation.x(), 4);
  EXPECT_DOUBLE_EQ(reader.lookupTransform("map", "aux", 20).pose.translation.x(), 5);
  EXPECT_FALSE(reader.getFrameId("broken"));
  const auto sensor = reader.getFrameId("sensor").id;
  EXPECT_EQ(writer.frame_stats(sensor).wake_calls, 1U);

  const auto samples = writer.insert_batch({
    {"mount", "sensor", 30, x(5)}, {"mount", "sensor", 25, x(99)},
  });
  ASSERT_EQ(samples.size(), 2U);
  ASSERT_EQ(samples[0].result.status, InsertStatus::accepted);
  EXPECT_EQ(samples[1].result.status, InsertStatus::older);
  EXPECT_EQ(samples[1].result.previous, 30);
  EXPECT_EQ(writer.graph().revision, after.revision);
  EXPECT_EQ(writer.frame_stats(sensor).wake_calls, 2U);

  const auto reparented = writer.insert_batch({
    {"map", "sensor", 40, x(6)}, {"map", "aux", 40, x(7)},
  });
  ASSERT_EQ(reparented.size(), 2U);
  EXPECT_TRUE(reparented[0].result.topology_changed);
  EXPECT_TRUE(reparented[1].result.topology_changed);
  EXPECT_EQ(writer.frame_stats(sensor).wake_calls, 3U);
  EXPECT_EQ(writer.graph().revision, after.revision + 2);
  EXPECT_DOUBLE_EQ(reader.lookupTransform("map", "sensor", 40).pose.translation.x(), 6);
  EXPECT_DOUBLE_EQ(reader.lookupTransform("map", "aux", 40).pose.translation.x(), 7);
  EXPECT_DOUBLE_EQ(reader.lookupTransform("map", "sensor", 20).pose.translation.x(), 4);
}

TEST(Registry, BatchCommitsAcceptedUpdatesAfterRingCreationFailure)
{
  Namespace ns;
  GraphWriter writer(ns.writer);
  const auto graph = writer.graph();
  auto blocker = SharedMemory::create(frame_object("/" + graph.instance_id, 3), 4096);
  const auto results = writer.insert_batch({
    {"map", "sensor", 10, x(1)}, {"map", "blocked", 10, x(2)}, {"map", "mount", 10, x(3), true},
  });
  ASSERT_EQ(results.size(), 3U);
  EXPECT_EQ(results[0].result.status, InsertStatus::accepted);
  ASSERT_TRUE(results[1].error);
  EXPECT_THROW(std::rethrow_exception(results[1].error), std::system_error);
  EXPECT_EQ(results[2].result.status, InsertStatus::accepted);
  EXPECT_EQ(writer.graph().revision, graph.revision + 2);
  Buffer reader(ns.reader);
  EXPECT_FALSE(reader.getFrameId("blocked"));
  EXPECT_EQ(reader.lookupTransform("map", "sensor", 10).status, Status::ok);
  EXPECT_EQ(reader.lookupTransform("map", "mount", 10).status, Status::ok);
}

TEST(Registry, FallbackWaitsOnTopologyAndRing)
{
  Namespace ns;
  ns.reader.use_futex_waitv = false;
  GraphWriter writer(ns.writer);
  writer.insert("a", "child_a", 10, x(2), true);
  writer.insert("b", "child_b", 10, x(3), true);
  Buffer reader(ns.reader);
  EXPECT_EQ(reader.lookupTransform("child_a", "child_b", 10).status, Status::disconnected);
  auto pending = std::async(std::launch::async, [&] {
      return reader.lookupTransform("child_a", "child_b", 10, 1s);
    });
  std::this_thread::sleep_for(10ms);
  ASSERT_EQ(writer.insert("a", "b", 9, x(9)).status, InsertStatus::accepted);
  writer.insert("a", "b", 11, x(11));
  const auto connected = pending.get();
  ASSERT_TRUE(connected) << describe(connected.status);
  EXPECT_DOUBLE_EQ(connected.pose.translation.x(), 11);
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(reader.lookupTransform("child_a", "child_b", 30, 20ms).status, Status::timeout);
  EXPECT_GE(std::chrono::steady_clock::now() - start, 20ms);
}

TEST(Registry, ReservesConfiguredRingsUntilTheirFirstTransform)
{
  Namespace ns;
  ns.writer.capacities = {{"robot/lidar", 8}, {"robot/imu", 16}};
  ns.writer.preallocate_configured = true;
  ns.writer.max_frames = 1;
  EXPECT_THROW(GraphWriter(ns.writer), std::invalid_argument);
  ns.writer.max_frames = 3;  // Two configured children and their parent.

  GraphWriter writer(ns.writer);
  const auto initial_bytes = writer.stats().allocated;
  EXPECT_EQ(initial_bytes, sizeof(DiscoveryHeader) + registry_size(3) + ring_size(8) + ring_size(16));
  EXPECT_EQ(writer.stats().reserved_rings, 2U);
  EXPECT_EQ(writer.stats().dynamic_frames, 0U);
  Buffer reader(ns.reader);
  const auto lidar = reader.getFrameId("robot/lidar");
  const auto imu = reader.getFrameId("robot/imu");
  ASSERT_TRUE(lidar);
  ASSERT_TRUE(imu);
  const auto graph = writer.graph();
  ASSERT_EQ(graph.frames.size(), 2U);
  for (const auto & frame : graph.frames) {EXPECT_FALSE(frame.has_buffer);}

  const auto ring_prefix = "/" + graph.instance_id;
  const auto lidar_path = "/dev/shm" + frame_object(ring_prefix, lidar.id);
  const auto imu_path = "/dev/shm" + frame_object(ring_prefix, imu.id);
  struct stat before {}, after {};
  ASSERT_EQ(stat(lidar_path.c_str(), &before), 0);
  EXPECT_EQ(before.st_size, static_cast<off_t>(ring_size(8)));
  ASSERT_EQ(stat(imu_path.c_str(), &after), 0);
  EXPECT_EQ(after.st_size, static_cast<off_t>(ring_size(16)));
  EXPECT_EQ(writer.insert("map", "robot/lidar", 10, x(1)).status, InsertStatus::accepted);
  EXPECT_EQ(writer.stats().allocated, initial_bytes);
  EXPECT_EQ(writer.stats().reserved_rings, 1U);
  ASSERT_EQ(stat(lidar_path.c_str(), &after), 0);
  EXPECT_EQ(before.st_ino, after.st_ino);
  EXPECT_DOUBLE_EQ(reader.lookupTransform(reader.getFrameId("map"), lidar, 10).pose.translation.x(), 1);
  EXPECT_FALSE(reader.canTransform("map", "robot/imu", 10));

  ASSERT_EQ(writer.insert("map", "robot/imu", 10, x(2), true).status, InsertStatus::accepted);
  const auto page = static_cast<std::size_t>(sysconf(_SC_PAGESIZE));
  EXPECT_EQ(writer.stats().allocated, initial_bytes - ring_size(16) + page);
  EXPECT_EQ(writer.stats().reserved_rings, 0U);
  EXPECT_EQ(stat(imu_path.c_str(), &after), -1);
  EXPECT_EQ(errno, ENOENT);
  Buffer::FrameHistory imu_history;
  ASSERT_EQ(reader.frameHistory("robot/imu", imu_history), Status::ok);
  ASSERT_EQ(stat(("/dev/shm" + imu_history.frame.shm_name).c_str(), &after), 0);
  EXPECT_EQ(after.st_size, static_cast<off_t>(page));
  const auto lookup = reader.lookupTransform(reader.getFrameId("map"), imu, 1000);
  ASSERT_TRUE(lookup);
  EXPECT_DOUBLE_EQ(lookup.pose.translation.x(), 2);
}

TEST(Registry, EnforcesSharedMemoryBudgetAcrossStartupAndNewRings)
{
  Namespace ns;
  const auto page = static_cast<std::uint64_t>(sysconf(_SC_PAGESIZE));
  ns.writer.max_frames = page / ring_size(1) + 8U;
  const auto rounded = [page](std::uint64_t bytes) {return (bytes + page - 1) / page * page;};
  const auto baseline = page + rounded(registry_size(ns.writer.max_frames));
  ns.writer.default_capacity = 2048;
  const auto dynamic = rounded(ring_size(ns.writer.default_capacity));
  ns.writer.capacities = {{"reserved", ns.writer.default_capacity}};
  ns.writer.preallocate_configured = true;
  ns.writer.max_shm_bytes = baseline + dynamic - 1;
  EXPECT_THROW(GraphWriter{ns.writer}, std::invalid_argument);

  ns.writer.max_shm_bytes = baseline + dynamic + page;
  GraphWriter writer(ns.writer);
  Buffer reader(ns.reader);
  EXPECT_EQ(writer.stats().reserved_bytes, baseline + dynamic);
  EXPECT_EQ(writer.insert("unused_parent", "rejected", 1, x(1)).status,
    InsertStatus::shm_budget_exceeded);
  EXPECT_FALSE(reader.getFrameId("unused_parent"));
  EXPECT_FALSE(reader.getFrameId("rejected"));
  EXPECT_EQ(writer.stats().shm_budget_rejected, 1U);

  // A first static sample must be able to replace its larger, unpublished reservation.
  ASSERT_EQ(writer.insert("map", "reserved", 1, x(1), true).status, InsertStatus::accepted);
  EXPECT_EQ(writer.stats().reserved_bytes, baseline + page);
  ASSERT_EQ(writer.insert("map", "sensor", 2, x(2)).status, InsertStatus::accepted);
  for (std::size_t i = 1; i < page / ring_size(1); ++i) {
    ASSERT_EQ(writer.insert("map", "packed/" + std::to_string(i), 1, x(0), true).status,
      InsertStatus::accepted);
  }
  const auto revision = writer.graph().revision;
  EXPECT_EQ(writer.stats().reserved_bytes, ns.writer.max_shm_bytes);
  EXPECT_EQ(writer.insert("unused_parent", "rejected", 3, x(3), true).status,
    InsertStatus::shm_budget_exceeded);
  EXPECT_EQ(writer.graph().revision, revision);
  EXPECT_EQ(writer.stats().shm_budget_rejected, 2U);
  ASSERT_EQ(writer.insert("map", "sensor", 3, x(4)).status, InsertStatus::accepted);
  EXPECT_DOUBLE_EQ(reader.lookupTransform("map", "sensor", 3).pose.translation.x(), 4);
  Buffer::BufferInfo info;
  ASSERT_EQ(reader.bufferInfo(info), Status::ok);
  EXPECT_EQ(info.reserved_shm_bytes, ns.writer.max_shm_bytes);
}

TEST(Registry, CommittedHistorySurvivesOwnerExitUntilReplacement)
{
  Namespace ns;
  const auto child = fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    GraphWriter writer(ns.writer);
    writer.insert("map", "base", 10, x(7));
    writer.insert("base", "laser", 10, x(2), true);
    _exit(0);  // Leave the committed registry online without running destructors.
  }
  int status{};
  ASSERT_EQ(waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status));
  ASSERT_EQ(WEXITSTATUS(status), 0);

  Buffer reader(ns.reader);
  const auto map = reader.getFrameId("map");
  const auto laser = reader.getFrameId("laser");
  ASSERT_EQ(reader.prepare(map, laser), Status::ok);
  // Cross the former three-second expiry with no owner process.
  std::this_thread::sleep_for(3100ms);
  const auto latest = reader.lookupTransform(map, laser, 0);
  ASSERT_EQ(latest.status, Status::ok);
  EXPECT_EQ(latest.timestamp, 10);
  EXPECT_DOUBLE_EQ(latest.pose.translation.x(), 9);
  const Timestamp stamp = 10;
  double matrix[16];
  ASSERT_TRUE(reader.batch(map, laser, &stamp, 1, matrix));
  EXPECT_DOUBLE_EQ(matrix[3], 9);
  EXPECT_EQ(reader.lookupTransform("map", "laser", 11, 10ms).status, Status::timeout);

  GraphWriter replacement(ns.writer);
  replacement.insert("map", "laser", 20, x(3));
  EXPECT_EQ(reader.lookupTransform(map, laser, 0).status, Status::stale_handle);
  EXPECT_DOUBLE_EQ(reader.lookupTransform("map", "laser", 0).pose.translation.x(), 3);
}

TEST(Registry, StartupCrashAndRecoveryInIndependentProcess)
{
  Namespace ns;
  int commands[2], ready[2];
  ASSERT_EQ(pipe(commands), 0);
  ASSERT_EQ(pipe(ready), 0);
  const auto child = fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    close(commands[1]);
    close(ready[0]);
    char byte;
    if (read(commands[0], &byte, 1) != 1) {_exit(1);}
    GraphWriter writer(ns.writer);
    writer.insert("root", "sensor", 1, x(7), true);
    if (write(ready[1], "x", 1) != 1 || read(commands[0], &byte, 1) != 1) {_exit(2);}
    auto mapping = SharedMemory::open_writer("/" + writer.graph().instance_id + "_registry",
        registry_size(ns.writer.max_frames));
    auto * header = static_cast<RegistryHeader *>(mapping.writable());
    header->revision.fetch_add(1);  // Inject a process exit mid-transaction.
    _exit(0);
  }
  close(commands[0]);
  close(ready[1]);
  Buffer reader(ns.reader);
  EXPECT_EQ(reader.lookupTransform("root", "sensor", 1).status, Status::listener_unavailable);
  auto delayed = std::async(std::launch::async, [&] {
      return reader.lookupTransform("root", "sensor", 1, 1s);
    });
  std::this_thread::sleep_for(10ms);
  ASSERT_EQ(write(commands[1], "x", 1), 1);
  char byte;
  ASSERT_EQ(read(ready[0], &byte, 1), 1);
  const auto initial = delayed.get();
  ASSERT_TRUE(initial) << describe(initial.status);
  EXPECT_DOUBLE_EQ(initial.pose.translation.x(), 7);

  const auto handle = reader.getFrameId("sensor");
  Buffer::FrameHistory old_history;
  ASSERT_EQ(reader.frameHistory("sensor", old_history), Status::ok);
  const auto old_page = "/dev/shm" + old_history.frame.shm_name;
  const auto stable_name = "/dev/shm" + namespace_base(ns.writer) + "_discovery";
  struct stat before {}, after {};
  ASSERT_EQ(stat(stable_name.c_str(), &before), 0);
  ASSERT_EQ(write(commands[1], "x", 1), 1);
  close(commands[1]);
  close(ready[0]);
  int child_status{};
  ASSERT_EQ(waitpid(child, &child_status, 0), child);
  ASSERT_TRUE(WIFEXITED(child_status));
  ASSERT_EQ(WEXITSTATUS(child_status), 0);
  EXPECT_EQ(reader.lookupTransform("root", "sensor", 1).status, Status::busy);
  EXPECT_EQ(reader.lookupTransform("root", "sensor", 1, 10ms).status, Status::timeout);
  GraphWriter replacement(ns.writer);
  replacement.insert("root", "sensor", 1, x(22), true);
  EXPECT_EQ(stat(old_page.c_str(), &after), -1);
  EXPECT_EQ(errno, ENOENT);
  ASSERT_EQ(stat(stable_name.c_str(), &after), 0);
  EXPECT_EQ(before.st_ino, after.st_ino);
  EXPECT_EQ(reader.lookupTransform(reader.getFrameId("root"), handle, 1).status,
    Status::stale_handle);
  EXPECT_DOUBLE_EQ(reader.lookupTransform("root", "sensor", 1).pose.translation.x(), 22);
}

TEST(Registry, ConcurrentPublicationAndFullLookup)
{
  Namespace ns;
  ns.writer.max_frames = 512;
  GraphWriter writer(ns.writer);
  writer.insert("fixed", "source", 1, x(5), true);
  writer.insert("fixed", "target", 40, x(2), true);
  Buffer reader(ns.reader);
  std::atomic<bool> done{false};
  std::atomic<unsigned> bad{0};
  std::thread reading([&] {
      while (!done.load()) {
        const auto result = reader.lookupTransform("target", 40, "source", 30, "fixed");
        if ((result && result.pose.translation.x() != 3) ||
          (!result && result.status != Status::busy))
        {
          ++bad;
        }
      }
    });
  for (int i = 0; i < 250; ++i) {
    writer.insert("fixed", "new/" + std::to_string(i), i, x(i), true);
  }
  done.store(true);
  reading.join();
  EXPECT_EQ(bad.load(), 0U);
  EXPECT_TRUE(reader.getFrameId("new/249"));
}

TEST(Registry, SharedReadersPreparePathsDuringRefreshAndClear)
{
  Namespace ns;
  ns.writer.max_frames = 512;
  GraphWriter writer(ns.writer);
  Buffer reader(ns.reader), other(ns.reader);
  const std::string prefix = "camera/optical_frame_";
  for (int i = 0; i < 160; ++i) {
    ASSERT_EQ(writer.insert("map", prefix + std::to_string(i), 1, x(i), true).status,
      InsertStatus::accepted);
  }
  const auto root = reader.getFrameId("map");
  std::vector<FrameHandle> handles;
  for (int i = 0; i < 160; ++i) {
    handles.push_back(reader.getFrameId(prefix + std::to_string(i)));
    ASSERT_TRUE(handles.back());
  }

  std::promise<void> start;
  auto ready = start.get_future().share();
  auto read = [&](int offset) {
      ready.wait();
      for (int i = 0; i < 640; ++i) {
        const auto index = (i + offset) % handles.size();
        const auto status = reader.prepare(root, handles[index]);
        if (status != Status::ok && status != Status::busy) {return false;}
        const auto result = reader.lookupTransform("map", prefix + std::to_string(index), 1);
        if (result ? result.pose.translation.x() != index : result.status != Status::busy) {
          return false;
        }
      }
      return true;
    };
  auto first = std::async(std::launch::async, read, 0);
  auto second = std::async(std::launch::async, read, 80);
  start.set_value();
  for (int i = 0; i < 128; ++i) {
    if (i % 16 == 0) {other.clearCache();}
    EXPECT_EQ(writer.insert("map", "extra_" + std::to_string(i), 1, x(i), true).status,
      InsertStatus::accepted);
    EXPECT_TRUE(other.getFrameId("extra_" + std::to_string(i)));
  }
  EXPECT_TRUE(first.get());
  EXPECT_TRUE(second.get());
  EXPECT_DOUBLE_EQ(reader.lookupTransform("map", "extra_127", 1).pose.translation.x(), 127);
}

TEST(Registry, FutexVectorOrDocumentedFallback)
{
  Namespace ns;
  GraphWriter writer(ns.writer);
  auto mapping = SharedMemory::open(namespace_base(ns.writer) + "_discovery", sizeof(DiscoveryHeader));
  const auto * header = static_cast<const DiscoveryHeader *>(mapping.data());
  const auto captured = observe(header->notification);
  writer.stop();
  const auto deadline = std::chrono::steady_clock::now() + 100ms;
  const auto status = wait_many(&captured, 1, deadline);
  if (status == WaitStatus::unsupported) {
    EXPECT_EQ(wait(captured, deadline), WaitStatus::changed);
  } else {
    EXPECT_EQ(status, WaitStatus::changed);
  }
}
