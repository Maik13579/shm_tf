// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Exercise wraparound, read-only mappings, and cross-process slot validation.

#include <gtest/gtest.h>
#include <linux/futex.h>
#include <signal.h>
#include <sys/syscall.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include <climits>
#include <future>
#include <thread>

#include "shm_tf_core/ring.hpp"

using namespace shm_tf;
using namespace std::chrono_literals;

namespace
{
std::string name(const char * test)
{
  return "/shm_tf_test_" + std::to_string(getpid()) + "_" + test;
}

Sample sample(Timestamp time, FrameId parent = 2)
{
  return {time, parent, {Eigen::Quaterniond::Identity(), Eigen::Vector3d::Constant(time)}};
}
}  // namespace

TEST(Pose, CompositionAndInterpolation)
{
  const Pose first{Eigen::Quaterniond(Eigen::AngleAxisd(1.0, Eigen::Vector3d::UnitZ())),
    {2.0, 3.0, 4.0}};
  const Pose second{Eigen::Quaterniond(Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitX())),
    {6.0, -2.0, 1.0}};
  EXPECT_TRUE((first * second).matrix().isApprox(first.matrix() * second.matrix()));
  EXPECT_TRUE((first * first.inverse()).matrix().isApprox(Eigen::Matrix4d::Identity()));
  EXPECT_TRUE(first.interpolate(second, 0.5).translation.isApprox(Eigen::Vector3d(4.0, 0.5, 2.5)));
}

TEST(Ring, LayoutAndPolicy)
{
  for (auto capacity : {1U, 2U, 4U, 1024U}) {
    EXPECT_EQ(payload_offset(capacity) % 64U, 0U);
  }
  EXPECT_THROW(RingWriter(name("invalid"), 1, 3, false), std::invalid_argument);
  RingWriter writer(name("policy"), 1, 4, false);
  RingReader reader(name("policy"), ring_size(4), 1, 4, false);
  const auto & view = reader.view();
  Sample result;
  EXPECT_EQ(view.lookup(1, result), Status::empty);
  EXPECT_EQ(writer.insert(sample(10)), InsertStatus::accepted);
  EXPECT_EQ(writer.insert(sample(10)), InsertStatus::duplicate);
  EXPECT_EQ(writer.insert(sample(10, 3)), InsertStatus::conflict);
  EXPECT_EQ(writer.insert(sample(9)), InsertStatus::older);
  EXPECT_EQ(writer.insert(sample(20, 1)), InsertStatus::invalid);
  EXPECT_EQ(view.lookup(9, result), Status::past);
  EXPECT_EQ(view.lookup(11, result), Status::future);
  for (auto time : {20, 30, 40, 50, 60}) {writer.insert(sample(time));}
  EXPECT_EQ(view.lookup(20, result), Status::past);
  EXPECT_EQ(view.lookup(30, result), Status::ok);
  SearchCursor cursor;
  std::uint64_t selected{};
  ASSERT_EQ(view.lookup(40, result, 0, &cursor, &selected), Status::ok);
  EXPECT_EQ(selected, 4U);
  EXPECT_EQ(result.timestamp, 40);
  ASSERT_EQ(view.lookup(40, result, 0, &cursor), Status::ok);
  EXPECT_EQ(view.lookup(47, result, 0, &cursor), Status::ok);
  EXPECT_DOUBLE_EQ(result.pose.translation.x(), 47.0);
  EXPECT_EQ(writer.insert(sample(70, 3)), InsertStatus::accepted);
  EXPECT_EQ(view.lookup(65, result), Status::ok);
  EXPECT_EQ(result.parent, 2U);
  EXPECT_DOUBLE_EQ(result.pose.translation.x(), 60.0);
  const auto previous = view.header->latest.load();
  const auto wakes = writer.wake_calls();
  writer.reset();
  EXPECT_EQ(writer.wake_calls(), wakes + 1);
  EXPECT_EQ(view.lookup(0, result), Status::empty);
  ASSERT_EQ(writer.insert(sample(5)), InsertStatus::accepted);
  EXPECT_GT(view.header->latest.load(), previous);
  EXPECT_EQ(view.lookup(0, result), Status::ok);
  EXPECT_EQ(result.timestamp, 5);
  EXPECT_EQ(mprotect(const_cast<RingHeader *>(view.header), ring_size(4), PROT_READ | PROT_WRITE), -1);
}

TEST(Ring, StaticAndDynamicCapacityOne)
{
  RingWriter fixed(name("static"), 1, 1, true);
  fixed.insert(sample(10));
  fixed.insert(sample(4));
  fixed.reset();
  Sample out;
  ASSERT_EQ(fixed.view().lookup(-200, out), Status::ok);
  EXPECT_EQ(out.timestamp, 4);
  RingWriter dynamic(name("one"), 1, 1, false);
  dynamic.insert(sample(10));
  EXPECT_EQ(dynamic.view().lookup(10, out), Status::ok);
  dynamic.insert(sample(20));
  EXPECT_EQ(dynamic.view().lookup(10, out), Status::past);
  EXPECT_EQ(dynamic.view().lookup(20, out), Status::ok);
}

TEST(Ring, MultipleIndependentReadersAndWake)
{
  const auto shared_name = name("stress");
  RingWriter writer(shared_name, 1, 8, false);
  int ready[2];
  ASSERT_EQ(pipe(ready), 0);
  constexpr Timestamp end = 80000;
  pid_t children[3];
  for (auto & child : children) {
    child = fork();
    ASSERT_GE(child, 0);
    if (child != 0) {continue;}
    close(ready[0]);
    RingReader reader(shared_name, ring_size(8), 1, 8, false);
    const auto & view = reader.view();
    const auto watched = observe(view.header->notification);
    if (write(ready[1], "x", 1) != 1) {_exit(1);}
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    if (wait(watched, deadline) != WaitStatus::changed) {_exit(2);}
    while (std::chrono::steady_clock::now() < deadline) {
      Sample result;
      if (view.lookup(0, result) != Status::ok) {continue;}
      if (result.pose.translation != Eigen::Vector3d::Constant(result.timestamp) ||
        result.parent != static_cast<FrameId>(2 + result.timestamp % 2) ||
        result.pose.rotation.coeffs() != Eigen::Quaterniond::Identity().coeffs())
      {
        _exit(3);
      }
      if (result.timestamp == end) {_exit(0);}
    }
    _exit(4);
  }
  close(ready[1]);
  char byte;
  for (auto child : children) {
    (void) child;
    ASSERT_EQ(read(ready[0], &byte, 1), 1);
  }
  close(ready[0]);
  for (Timestamp time = 1; time <= end; ++time) {
    writer.insert(sample(time, 2 + time % 2));
  }
  for (auto child : children) {
    int status{};
    ASSERT_EQ(waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), 0);
  }
  const auto observed = observe(writer.view().header->notification);
  EXPECT_EQ(wait(observed, std::chrono::steady_clock::now() + 2ms), WaitStatus::timeout);
  writer.signal();
  EXPECT_EQ(wait(observed, std::chrono::steady_clock::now() + 1s), WaitStatus::changed);
}

TEST(Ring, RejectsIncompleteWriteAfterProcessExit)
{
  const auto shared_name = name("interrupted_writer");
  RingWriter writer(shared_name, 1, 4, false);
  writer.insert(sample(10));
  writer.insert(sample(20));
  RingReader reader(shared_name, ring_size(4), 1, 4, false);
  const auto child = fork();
  ASSERT_GE(child, 0);
  if (!child) {
    auto mapping = SharedMemory::open_writer(shared_name, ring_size(4));
    auto * bytes = static_cast<std::byte *>(mapping.writable());
    auto * metadata = reinterpret_cast<SampleMetadata *>(bytes + sizeof(RingHeader));
    auto * payload = reinterpret_cast<SamplePayload *>(bytes + payload_offset(4));
    metadata[1].version.store((5U << 1) | 1U, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    payload[1].translation[0].store(999.0, std::memory_order_relaxed);
    _exit(0);
  }
  int status{};
  ASSERT_EQ(waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status));
  ASSERT_EQ(WEXITSTATUS(status), 0);
  Sample result;
  EXPECT_FALSE(reader.view().read(1, result));
  EXPECT_EQ(reader.view().lookup(10, result), Status::busy);
  ASSERT_EQ(reader.view().lookup(20, result), Status::ok);
  EXPECT_EQ(result.timestamp, 20);
  EXPECT_DOUBLE_EQ(result.pose.translation.x(), 20.0);
}

TEST(Ring, InterruptedAndSpuriousFutexWakes)
{
  struct sigaction action {}, previous {};
  action.sa_handler = +[](int) {};
  sigemptyset(&action.sa_mask);
  ASSERT_EQ(sigaction(SIGUSR1, &action, &previous), 0);
  const auto shared_name = name("wakes");
  RingWriter writer(shared_name, 1, 4, false);
  RingReader reader(shared_name, ring_size(4), 1, 4, false);
  const auto observed = observe(reader.view().header->notification);
  for (const bool interrupt : {true, false}) {
    std::promise<WaitStatus> completion;
    auto complete = completion.get_future();
    std::thread waiting([&] {
        completion.set_value(wait(observed, std::chrono::steady_clock::now() + 500ms));
      });
    for (unsigned i = 0; i < 10 && complete.wait_for(2ms) != std::future_status::ready; ++i) {
      if (interrupt) {
        pthread_kill(waiting.native_handle(), SIGUSR1);
      } else {
        const auto count = syscall(SYS_futex, observed.counter, FUTEX_WAKE, INT_MAX, nullptr,
          nullptr, 0);
        EXPECT_GE(count, 0);
      }
    }
    waiting.join();
    EXPECT_EQ(complete.get(), interrupt ? WaitStatus::interrupted : WaitStatus::changed);
    EXPECT_EQ(observe(reader.view().header->notification).observed, observed.observed);
  }
  EXPECT_EQ(sigaction(SIGUSR1, &previous, nullptr), 0);
}
