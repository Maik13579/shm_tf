// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Measure concurrent readers, futex waiting, and registry lifecycle costs.

#include <sys/wait.h>
#include <unistd.h>

#include <functional>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>

#include "measure.hpp"
#include "tf2_shm_core/buffer.hpp"

namespace
{
using namespace std::chrono_literals;
using bench::Clock;
using tf2_shm::Timestamp;

struct Config
{
  tf2_shm::WriterOptions writer;
  tf2_shm::BufferOptions client;

  Config()
  {
    writer.shm_namespace = "bench_" + std::to_string(getpid()) + "_" +
      std::to_string(tf2_shm::monotonic_now_ns());
    writer.max_frames = 256;
    writer.default_capacity = 128;
    writer.liveness_lease = 10s;
    client.shm_namespace = writer.shm_namespace;
  }
};

tf2_shm::Pose pose(double x)
{
  return {Eigen::Quaterniond::Identity(), Eigen::Vector3d(x, 0, 0)};
}

struct Counters
{
  std::size_t count{}, errors{}, retries{};
  double elapsed{}, cpu{}, checksum{};
};

bool transfer(int fd, void * data, std::size_t size, bool writing)
{
  auto * pointer = static_cast<std::byte *>(data);
  while (size) {
    const auto bytes = writing ? write(fd, pointer, size) : read(fd, pointer, size);
    if (bytes < 0 && errno == EINTR) {continue;}
    if (bytes <= 0) {return false;}
    pointer += bytes;
    size -= bytes;
  }
  return true;
}

void contention(unsigned readers, bool processes, bool same_frame, double seconds)
{
  Config config;
  tf2_shm::GraphWriter writer(config.writer);
  const unsigned children = same_frame ? 1 : readers;
  std::vector<std::string> frames;
  for (unsigned child = 0; child < children; ++child) {
    frames.push_back(bench::frame(child));
    writer.insert("root", frames.back(), 1, pose(1));
  }
  constexpr std::size_t limit = 100000;
  const auto start = Clock::now() + 60ms;
  const auto end = start + std::chrono::duration<double>(seconds);
  auto read_work = [&](unsigned i) {
      tf2_shm::Buffer buffer(config.client);
      const auto root = buffer.getFrameId("root");
      const auto frame = buffer.getFrameId(frames[same_frame ? 0 : i]);
      buffer.prepare(root, frame);
      std::this_thread::sleep_until(start);
      bench::Measurements result(limit);
      const auto cpu_start = bench::cpu_seconds();
      timespec thread_start{}, thread_end{};
      clock_gettime(CLOCK_THREAD_CPUTIME_ID, &thread_start);
      result.start();
      while (Clock::now() < end) {
        const auto begin = Clock::now();
        const auto lookup = buffer.lookupTransform(root, frame, 0);
        result.record(begin);
        result.retries += lookup.retries;
        if (!lookup || lookup.pose.translation.x() != static_cast<double>(lookup.timestamp)) {
          ++result.errors;
        } else {
          result.checksum += lookup.pose.translation.x();
        }
        if (result.samples.size() == limit) {break;}
      }
      result.end();
      clock_gettime(CLOCK_THREAD_CPUTIME_ID, &thread_end);
      result.cpu = processes ? bench::cpu_seconds() - cpu_start :
        (thread_end.tv_sec - thread_start.tv_sec) +
        (thread_end.tv_nsec - thread_start.tv_nsec) / 1e9;
      return result;
    };

  struct Child {pid_t pid; int fd;};
  std::vector<Child> forks;
  std::vector<std::thread> threads;
  std::vector<bench::Measurements> observations(readers, bench::Measurements(0));
  for (unsigned i = 0; i < readers; ++i) {
    if (!processes) {
      threads.emplace_back([&, i] {observations[i] = read_work(i);});
      continue;
    }
    int pipe_ends[2];
    if (pipe(pipe_ends) < 0) {throw std::runtime_error("pipe failed");}
    const auto pid = fork();
    if (pid < 0) {throw std::runtime_error("fork failed");}
    if (!pid) {
      close(pipe_ends[0]);
      auto result = read_work(i);
      Counters counters{result.samples.size(), result.errors, result.retries,
        result.elapsed, result.cpu, result.checksum};
      const bool sent = transfer(pipe_ends[1], &counters, sizeof(counters), true) &&
        transfer(pipe_ends[1], result.samples.data(), counters.count * sizeof(double), true);
      _exit(sent ? 0 : 1);
    }
    close(pipe_ends[1]);
    forks.push_back({pid, pipe_ends[0]});
  }
  std::this_thread::sleep_until(start);
  Timestamp stamp = 1;
  bench::Measurements writes(limit);
  writes.start();
  while (Clock::now() < end) {
    for (const auto & frame : frames) {
      const auto begin = Clock::now();
      ++stamp;
      writer.insert("root", frame, stamp, pose(stamp));
      writes.record(begin);
    }
    if (writes.samples.size() >= limit) {break;}
  }
  writes.end();
  for (auto & thread : threads) {thread.join();}
  for (unsigned i = 0; i < forks.size(); ++i) {
    const auto child = forks[i];
    Counters counters;
    if (!transfer(child.fd, &counters, sizeof(counters), false) || counters.count > limit) {
      throw std::runtime_error("reader report failed");
    }
    auto & result = observations[i];
    result.samples.resize(counters.count);
    if (!transfer(child.fd, result.samples.data(), counters.count * sizeof(double), false)) {
      throw std::runtime_error("reader samples incomplete");
    }
    close(child.fd);
    int status{};
    waitpid(child.pid, &status, 0);
    if (!WIFEXITED(status) || WEXITSTATUS(status)) {throw std::runtime_error("reader failed");}
    result.errors = counters.errors;
    result.retries = counters.retries;
    result.elapsed = counters.elapsed;
    result.cpu = counters.cpu;
    result.checksum = counters.checksum;
  }
  bench::Measurements aggregate(0);
  for (auto & result : observations) {
    aggregate.samples.insert(aggregate.samples.end(), result.samples.begin(), result.samples.end());
    aggregate.elapsed = std::max(aggregate.elapsed, result.elapsed);
    aggregate.cpu += result.cpu;
    aggregate.errors += result.errors;
    aggregate.retries += result.retries;
    aggregate.checksum += result.checksum;
  }
  const std::string workload = std::string(processes ? "processes_" : "threads_") +
    (same_frame ? "same_frame" : "different_frames");
  writes.print("shm_writer", workload, 128, 1, readers);
  aggregate.print("shm_readers", workload, 128, 1, readers);
}

void waits(unsigned readers, unsigned rounds)
{
  Config config;
  tf2_shm::GraphWriter writer(config.writer);
  tf2_shm::Buffer buffer(config.client);
  auto clock = std::make_shared<rclcpp::Clock>();
  tf2_ros::Buffer standard(clock);
  standard.setUsingDedicatedThread(true);

  auto store = [&](Timestamp time) {
      writer.insert("root", "a", time, pose(time));
      writer.insert("a", "b", time, pose(time));
      for (const auto & [parent, child] : {std::pair{"root", "a"}, std::pair{"a", "b"}}) {
        geometry_msgs::msg::TransformStamped tf;
        tf.header.frame_id = parent;
        tf.child_frame_id = child;
        tf.header.stamp.nanosec = static_cast<std::uint32_t>(time);
        tf.transform.rotation.w = 1.0;
        tf.transform.translation.x = static_cast<double>(time);
        standard.setTransform(tf, "bench");
      }
    };
  Timestamp t = 1;
  store(t);
  for (const bool native : {true, false}) {
    for (const bool timeout : {false, true}) {
      bench::Measurements runs(readers * rounds);
      runs.start();
      for (unsigned i = 0; i < rounds; ++i) {
        const auto requested = ++t;
        std::atomic<unsigned> ready{0};
        std::vector<double> samples(readers);
        std::vector<std::thread> tasks;
        std::atomic<unsigned> failures{0};
        std::atomic<Timestamp> insertion{0};
        for (unsigned j = 0; j < readers; ++j) {
          tasks.emplace_back([&, j] {
              const auto begin = tf2_shm::monotonic_now_ns();
              ++ready;
              const bool found = native ? buffer.canTransform("root", "b", requested, 20ms) :
                standard.canTransform("root", "b", tf2::TimePoint(tf2::Duration(requested)), 20ms);
              const auto ended = tf2_shm::monotonic_now_ns();
              const auto inserted = insertion.load();
              samples[j] = static_cast<double>(ended - (timeout || !inserted ? begin : inserted));
              if (found == timeout) {++failures;}
            });
        }
        while (ready.load() != readers) {std::this_thread::yield();}
        if (!timeout) {
          std::this_thread::sleep_for(2ms);
          insertion.store(tf2_shm::monotonic_now_ns());
          store(requested);
        }
        for (auto & task : tasks) {task.join();}
        runs.errors += failures.load();
        runs.samples.insert(runs.samples.end(), samples.begin(), samples.end());
      }
      runs.end();
      runs.print(native ? "shm_futex" : "tf2_poll", timeout ? "timeout" : "two_missing_wake",
        128, 2, readers);
    }
  }
  for (const bool wake : {false, true}) {
    bench::Measurements runs(10000);
    std::atomic<std::uint32_t> counter{0};
    runs.start();
    for (unsigned i = 0; i < 10000; ++i) {
      const auto begin = Clock::now();
      if (wake) {tf2_shm::notify(counter);} else {counter.store(i, std::memory_order_release);}
      runs.record(begin);
    }
    runs.end();
    runs.print("linux_futex", wake ? "wake_no_waiters" : "store_only", 0, 0);
  }
  bench::Measurements with_waiters(rounds);
  with_waiters.start();
  for (unsigned round = 0; round < rounds; ++round) {
    std::atomic<std::uint32_t> counter{0};
    std::atomic<unsigned> ready{0};
    std::vector<std::thread> tasks;
    for (unsigned i = 0; i < readers; ++i) {
      tasks.emplace_back([&] {
          const auto observed = tf2_shm::observe(counter);
          ++ready;
          tf2_shm::wait(observed, Clock::now() + 200ms);
        });
    }
    while (ready.load() != readers) {std::this_thread::yield();}
    std::this_thread::sleep_for(1ms);
    const auto begin = Clock::now();
    const auto woken = tf2_shm::notify(counter);
    with_waiters.record(begin);
    if (woken >= 0) {with_waiters.checksum += woken;} else {++with_waiters.errors;}
    for (auto & task : tasks) {task.join();}
  }
  with_waiters.end();
  with_waiters.print("linux_futex", "wake_with_waiters", 0, 0, readers);

}

void registry(unsigned rounds)
{
  Config config;
  config.writer.max_frames = std::max(256U, 2 * rounds + 36U);
  auto writer = std::make_unique<tf2_shm::GraphWriter>(config.writer);
  writer->insert("root", "leaf", 1, pose(5), true);
  tf2_shm::Buffer existing(config.client);
  const auto root = existing.getFrameId("root");
  const auto leaf = existing.getFrameId("leaf");
  existing.prepare(root, leaf);
  // Measure attachment and lazy mapping without reusing the prepared reader's cache.
  auto cold_client_options = config.client;
  cold_client_options.use_shared_backend = false;
  auto discovery_mapping = tf2_shm::SharedMemory::open(
    tf2_shm::namespace_base(config.writer) + "_discovery", sizeof(tf2_shm::DiscoveryHeader));
  const auto * discovery = static_cast<const tf2_shm::DiscoveryHeader *>(discovery_mapping.data());
  const auto graph = writer->graph();
  auto registry_mapping = tf2_shm::SharedMemory::open("/" + graph.instance_id + "_registry",
    tf2_shm::registry_size(config.writer.max_frames));
  const auto * registry_header = static_cast<const tf2_shm::RegistryHeader *>(registry_mapping.data());
  const auto token = discovery->state.load();
  for (const std::string workload : {"client_init", "attach_registry", "lazy_first_lookup",
      "registry_check", "cached_lookup", "refresh_new_frame"})
  {
    bench::Measurements runs(rounds);
    runs.start();
    for (unsigned i = 0; i < rounds; ++i) {
      const auto name = "frame_" + std::to_string(i);
      if (workload == "client_init") {
        const auto begin = Clock::now();
        tf2_shm::Buffer client(config.client);
        runs.record(begin);
      } else if (workload == "attach_registry" || workload == "lazy_first_lookup") {
        tf2_shm::Buffer client(cold_client_options);
        const auto begin = Clock::now();
        if (workload == "attach_registry") {
          if (!client.getFrameId("leaf")) {++runs.errors;}
        } else {
          if (!client.lookupTransform("root", "leaf", 1)) {++runs.errors;}
        }
        runs.record(begin);
      } else if (workload == "registry_check") {
        const auto begin = Clock::now();
        if (discovery->state.load(std::memory_order_acquire) == token &&
          registry_header->revision.load(std::memory_order_acquire) == graph.revision)
        {
          ++runs.checksum;
        }
        runs.record(begin);
      } else {
        if (workload == "refresh_new_frame") {
          writer->insert("root", workload + name, 1, pose(i), true);
        }
        const auto begin = Clock::now();
        if (workload == "refresh_new_frame") {
          if (!existing.getFrameId(workload + name)) {++runs.errors;}
        } else {
          const auto result = existing.lookupTransform(root, leaf, 1);
          if (!result) {++runs.errors;} else {runs.checksum += result.pose.translation.x();}
        }
        runs.record(begin);
      }
    }
    runs.end();
    runs.print("shm_registry", workload, 128, 1);
  }
  std::atomic<bool> importing{false};
  std::thread adding([&] {
      while (!importing.load()) {std::this_thread::yield();}
      for (unsigned i = 0; i < rounds; ++i) {
        writer->insert("root", "concurrent_" + std::to_string(i), 1, pose(i), true);
        std::this_thread::sleep_for(25us);
      }
    });
  bench::Measurements concurrent(rounds * 10U);
  concurrent.start();
  importing.store(true);
  for (unsigned i = 0; i < rounds * 10; ++i) {
    const auto begin = Clock::now();
    const auto result = existing.lookupTransform(root, leaf, 1);
    concurrent.record(begin);
    if (!result) {++concurrent.errors;}
    concurrent.retries += result.retries;
    std::this_thread::sleep_for(5us);
  }
  concurrent.end();
  adding.join();
  concurrent.print("shm_registry", "lookup_while_adding", 128, 1);
  std::atomic<std::uint32_t> probe{0};
  const auto watch = tf2_shm::observe(probe);
  probe.store(1);
  const auto vector_wait = tf2_shm::wait_many(&watch, 1, Clock::now() + 1s);
  std::cerr << "futex_waitv=" <<
    (vector_wait == tf2_shm::WaitStatus::changed ? "available" :
    (vector_wait == tf2_shm::WaitStatus::unsupported ? "unsupported" : "failed")) << '\n';
  std::cerr << "registry_bytes="  << tf2_shm::registry_size(config.writer.max_frames) << '\n';
  bench::Measurements wake(rounds);
  wake.start();
  for (unsigned i = 0; i < std::min(rounds, 32U); ++i) {
    const auto frame = "waited_" + std::to_string(i);
    std::atomic<int64_t> done{0};
    std::thread waiting([&] {
        existing.lookupTransform("root", frame, 1, 200ms);
        done.store(tf2_shm::monotonic_now_ns());
      });
    std::this_thread::sleep_for(1ms);
    const auto inserted = tf2_shm::monotonic_now_ns();
    writer->insert("root", frame, 1, pose(i), true);
    waiting.join();
    wake.samples.push_back(static_cast<double>(done.load() - inserted));
  }
  wake.end();
  wake.print("shm_registry", "unknown_frame_wake", 128, 1);
  bench::Measurements restart(rounds);
  restart.start();
  for (unsigned i = 0; i < std::min(rounds, 32U); ++i) {
    writer.reset();
    const auto begin = Clock::now();
    writer = std::make_unique<tf2_shm::GraphWriter>(config.writer);
    writer->insert("root", "leaf", 1, pose(i), true);
    if (!existing.lookupTransform("root", "leaf", 1)) {++restart.errors;}
    restart.record(begin);
  }
  restart.end();
  restart.print("shm_registry", "restart_and_reconnect", 128, 1);

  std::vector<std::unique_ptr<tf2_shm::Buffer>> idle;
  for (unsigned i = 0; i < 32; ++i) {
    idle.push_back(std::make_unique<tf2_shm::Buffer>(config.client));
    idle.back()->getFrameId("leaf");
  }
  bench::Measurements idle_run(1);
  idle_run.start();
  std::this_thread::sleep_for(200ms);
  idle_run.record(idle_run.started);
  idle_run.end();
  idle_run.print("shm_registry", "idle_clients", 128, 1, 32);
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    bench::header();
    const std::string mode = argc > 1 ? argv[1] : "contention";
    if (mode == "registry") {
      registry(argc > 2 ? std::stoul(argv[2]) : 100);
    } else if (mode == "wait") {
      rclcpp::init(argc, argv);
      waits(argc > 2 ? std::stoul(argv[2]) : 4, argc > 3 ? std::stoul(argv[3]) : 20);
      rclcpp::shutdown();
    } else if (mode == "contention") {
      const auto seconds = argc > 2 ? std::stod(argv[2]) : 0.1;
      for (const bool process : {false, true}) {
        for (const bool same : {true, false}) {
          for (const unsigned readers : {1U, 2U, 4U, 8U, 16U, 32U}) {
            contention(readers, process, same, seconds);
          }
        }
      }
    } else {
      throw std::invalid_argument("expected contention, wait, or registry");
    }
  } catch (const std::exception & error) {
    std::cerr << "contention benchmark: " << error.what() << '\n';
    return 1;
  }
}
