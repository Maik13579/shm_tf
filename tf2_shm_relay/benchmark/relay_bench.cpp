// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Measure the same writes at a local reader and at each loopback TCP destination.

#include "wire.hpp"

#include <tf2_shm_core/direct_ring_writer.hpp>
#include <tf2_shm_core/transform_writer.hpp>

#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
using namespace tf2_shm;
namespace
{
using Clock = std::chrono::steady_clock;
using Latencies = std::vector<double>;

struct Options
{
  std::string relay{"tf2_shm_relay"};
  int hosts{2}, hz{100}, seconds{5};
  bool dynamic{};
};

Options parse(int argc, char ** argv)
{
  Options opts;
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    if (key == "--dynamic") {opts.dynamic = true; continue;}
    if (++i == argc) {throw std::invalid_argument("Missing value for " + key);}
    if (key == "--relay") {opts.relay = argv[i]; continue;}
    std::size_t end{};
    const auto value = std::stoi(argv[i], &end);
    if (argv[i][end] != '\0') {throw std::invalid_argument("Expected an integer for " + key);}
    if (key == "--hosts") {opts.hosts = value;}
    else if (key == "--hz") {opts.hz = value;}
    else if (key == "--seconds") {opts.seconds = value;}
    else {throw std::invalid_argument("Unknown option " + key);}
  }
  if (opts.hosts < 2 || opts.hosts > 4 || opts.hz < 1 || opts.hz > 10000 ||
    opts.seconds < 1 || opts.seconds > 120)
  {
    throw std::invalid_argument("Expected 2–4 hosts, 1–10000 Hz and 1–120 seconds");
  }
  return opts;
}

struct Config
{
  std::string path = std::filesystem::temp_directory_path() / "relay_bench_XXXXXX";

  Config()
  {
    const int fd = mkstemp(path.data());
    if (fd < 0) {throw std::runtime_error("Cannot create relay configuration");}
    close(fd);
  }

  ~Config() {unlink(path.c_str());}
};

struct Host
{
  WriterOptions options;
  std::unique_ptr<GraphWriter> owner;
  std::unique_ptr<RingReader> reader;
  pid_t pid{-1};
  clockid_t cpu_clock{};
  double initial_cpu{};

  void create(const std::string & name, bool dynamic, bool source)
  {
    options.shm_namespace = name;
    options.liveness_lease = 180s;
    options.max_frames = 8;
    options.default_capacity = 4096;
    if (dynamic) {options.transform_writers[source ? "camera" : "relay"] = {{"tag_"}};}
    else {options.direct_writers = {{"base", "odom"}};}
    owner = std::make_unique<GraphWriter>(options);
  }

  void attach(bool dynamic, Deadline deadline)
  {
    while (Clock::now() < deadline) {
      for (const auto & frame : owner->graph().frames) {
        if (!frame.has_buffer || frame.name != (dynamic ? "tag_42" : "base")) {continue;}
        reader = std::make_unique<RingReader>(
          frame.shm_name, frame.shm_size, frame.id, frame.capacity, false);
        return;
      }
      std::this_thread::sleep_for(2ms);
    }
    throw std::runtime_error("Missing export ring");
  }

  void start(const Options & opts, const Config & config, const std::string & name)
  {
    const auto parent = getpid();
    pid = fork();
    if (pid < 0) {throw std::runtime_error("Cannot fork relay");}
    if (pid == 0) {
      if (prctl(PR_SET_PDEATHSIG, SIGTERM) || getppid() != parent) {_exit(1);}
      execlp(opts.relay.c_str(), opts.relay.c_str(), "--config", config.path.c_str(),
        "--host", name.c_str(), nullptr);
      _exit(127);
    }
    if (clock_getcpuclockid(pid, &cpu_clock)) {throw std::runtime_error("No relay CPU clock");}
  }

  double cpu() const
  {
    timespec t{};
    if (clock_gettime(cpu_clock, &t)) {throw std::runtime_error("Relay CPU clock unavailable");}
    return t.tv_sec + t.tv_nsec * 1e-9;
  }

  void stop()
  {
    int status{};
    if (kill(pid, SIGINT) || waitpid(pid, &status, 0) != pid) {
      throw std::runtime_error("Cannot stop relay");
    }
    pid = -1;
    if (status != 0) {throw std::runtime_error("Relay exited abnormally");}
  }

  ~Host()
  {
    if (pid > 0) {kill(pid, SIGKILL); waitpid(pid, nullptr, 0);}
  }
};

void publish(DirectRingWriter * direct, TransformWriter * dynamic, int id)
{
  Pose pose;
  pose.translation.x() = id;
  if (dynamic) {
    if (dynamic->try_enqueue(id % 2 ? "front" : "right", "tag_42", monotonic_now_ns(), pose) !=
      EnqueueStatus::queued) {throw std::runtime_error("Dynamic submission failed");}
  } else if (!direct || direct->insert(monotonic_now_ns(), pose) != InsertStatus::accepted) {
    throw std::runtime_error("Direct write failed");
  }
}

Latencies receive(const RingView & ring, int count, Deadline deadline)
{
  Latencies times;
  times.reserve(count);
  int previous = 0;
  uint64_t next = 2;  // Sequence 1 is the warm-up sample.
  while (previous < count && Clock::now() < deadline) {
    // Observe before reading latest so a concurrent write cannot be missed.
    const auto notification = observe(ring.header->notification);
    const auto latest = ring.header->latest.load(std::memory_order_acquire);
    next = std::max(next, ring.oldest(latest));
    while (next <= latest) {
      Sample sample;
      if (!ring.read(next++, sample)) {continue;}
      const auto elapsed = monotonic_now_ns() - sample.timestamp;
      const auto id = sample.pose.translation.x();
      if (id <= previous || id > count || id != std::floor(id) || elapsed < 0) {
        throw std::runtime_error("Invalid sample order, ID or timestamp");
      }
      previous = static_cast<int>(id);
      times.push_back(elapsed / 1000.0);
    }
    if (previous < count && wait(notification, deadline) == WaitStatus::error) {
      throw std::runtime_error("Reader wait failed");
    }
  }
  return times;
}

void report(const Options & opts, int host, Latencies times, double cpu_percent, int late)
{
  if (times.empty()) {throw std::runtime_error("No samples received");}
  std::sort(times.begin(), times.end());
  const auto percentile = [&](double p) {return times[std::ceil(p * times.size()) - 1];};
  const auto count = opts.hz * opts.seconds;
  // "tag_42" has six bytes. Both "front" and "right" have five.
  size_t bytes = times.size() * relay::wire::sample_size;
  if (opts.dynamic) {
    bytes += times.size() * (2 + 6 + 5);
  }
  if (host == 0) {bytes = 0;}
  std::cout << std::fixed << std::setprecision(2)
            << opts.hosts << ',' << opts.hz << ',' << opts.seconds << ',' << host << ','
            << count << ',' << times.size() << ',' << count - times.size() << ',' << late << ','
            << percentile(0.50) << ',' << percentile(0.95) << ',' << percentile(0.99) << ','
            << times.back() << ',' << cpu_percent << ',' << bytes / 1024.0 / opts.seconds << '\n';
}

bool run(const Options & opts)
{
  Config config;
  std::vector<Host> hosts(opts.hosts);
  const auto prefix = "relay_bench_" + std::to_string(getpid()) + "_" +
    std::to_string(monotonic_now_ns()) + "_";
  std::ofstream yaml(config.path);
  yaml.exceptions(std::ios::badbit | std::ios::failbit);
  yaml << "port: " << 40000 + getpid() % 20000 << "\nhosts:\n";
  for (int i = 0; i < opts.hosts; ++i) {
    hosts[i].create(prefix + std::to_string(i), opts.dynamic, i == 0);
    yaml << "  h" << i << ": {address: 127.0.0." << i + 1 << ", shm_namespace: "
         << hosts[i].options.shm_namespace;
    if (!i) {
      yaml << (opts.dynamic ? ", transform_writers: {camera: {child_prefixes: [tag_]}}" :
        ", frames: {base: odom}");
    }
    yaml << "}\n";
  }
  yaml.close();
  std::unique_ptr<DirectRingWriter> direct;
  std::unique_ptr<TransformWriter> dynamic;
  if (opts.dynamic) {dynamic = std::make_unique<TransformWriter>(hosts[0].options, "camera");}
  else {direct = std::make_unique<DirectRingWriter>(hosts[0].options, "odom", "base");}
  publish(direct.get(), dynamic.get(), 0);
  for (int i = 0; i < opts.hosts; ++i) {
    hosts[i].start(opts, config, "h" + std::to_string(i));
  }
  const auto deadline = Clock::now() + 5s;
  for (auto & host : hosts) {
    host.attach(opts.dynamic, deadline);
    const auto & header = *host.reader->view().header;
    while (!header.latest.load()) {
      if (Clock::now() >= deadline) {throw std::runtime_error("Relay warm-up timed out");}
      std::this_thread::sleep_for(2ms);
    }
  }

  const auto count = opts.seconds * opts.hz;
  const auto start = Clock::now() + 100ms;
  const auto end = start + std::chrono::seconds(opts.seconds);
  std::vector<std::future<Latencies>> results;
  for (const auto & host : hosts) {
    results.push_back(std::async(std::launch::async, receive,
        std::cref(host.reader->view()), count, end + 1s));
  }
  std::this_thread::sleep_until(start);
  for (auto & host : hosts) {host.initial_cpu = host.cpu();}
  constexpr auto second = std::chrono::nanoseconds(1s);
  int late = 0;
  for (int i = 0; i < count; ++i) {
    const auto due = start + i * second / opts.hz;
    std::this_thread::sleep_until(due);
    if (Clock::now() >= due + second / opts.hz) {++late;}
    publish(direct.get(), dynamic.get(), i + 1);
  }
  std::this_thread::sleep_until(end);
  const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
  std::vector<double> cpu;
  for (const auto & host : hosts) {cpu.push_back(100 * (host.cpu() - host.initial_cpu) / elapsed);}
  std::cout << "hosts,hz,seconds,host,sent,received,missed,late,p50_us,p95_us,p99_us,max_us,"
    "relay_cpu_pct,received_KiB_s\n";
  bool complete = true;
  for (int i = 0; i < opts.hosts; ++i) {
    auto times = results[i].get();
    if (times.size() != static_cast<size_t>(count)) {complete = false;}
    report(opts, i, std::move(times), cpu[i], late);
  }
  for (auto & host : hosts) {host.stop();}
  return complete;
}
}  // namespace

int main(int argc, char ** argv)
{
  constexpr auto usage = "Usage: tf2_shm_relay_bench [--hosts N] [--hz N] [--seconds N] "
    "[--dynamic] [--relay PATH]\n";
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << usage;
    return 0;
  }
  try {
    return run(parse(argc, argv)) ? 0 : 1;
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n' << usage;
    return 1;
  }
}
