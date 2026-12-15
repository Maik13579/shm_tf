// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Worker for delivery_bench.py. All simulated PCs share CLOCK_MONOTONIC.

#include "measure.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2_shm_core/buffer.hpp>
#include <tf2_shm_ros/transform_broadcaster.hpp>

#include <future>
#include <memory>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;
namespace
{
using bench::Clock;
using Samples = std::vector<double>;

double cpu(clockid_t clock)
{
  timespec time{};
  if (clock_gettime(clock, &time)) {throw std::runtime_error("Process CPU clock unavailable");}
  return time.tv_sec + time.tv_nsec * 1e-9;
}

double percentile(const Samples & sorted, double p)
{
  if (sorted.empty()) {throw std::runtime_error("No samples received");}
  return sorted[std::ceil(p * sorted.size()) - 1];
}

// Read every retained sequence even when several writes wake the reader together.
Samples receive(const tf2_shm::RingView & ring, uint64_t next, int count, tf2_shm::Deadline deadline)
{
  Samples times;
  times.reserve(count);
  int previous = 0;
  while (previous < count && Clock::now() < deadline) {
    const auto notification = tf2_shm::observe(ring.header->notification);
    const auto latest = ring.header->latest.load(std::memory_order_acquire);
    next = std::max(next, ring.oldest(latest));
    while (next <= latest) {
      tf2_shm::Sample sample;
      if (!ring.read(next++, sample)) {continue;}
      const auto elapsed = tf2_shm::monotonic_now_ns() - sample.timestamp;
      const auto id = sample.pose.translation.x();
      if (id == 0 && !previous) {continue;}  // Discovery warm-up.
      if (id <= previous || id > count || id != std::floor(id) || elapsed < 0) {
        throw std::runtime_error("Invalid sample order, ID or timestamp");
      }
      previous = static_cast<int>(id);
      times.push_back(elapsed / 1000.0);
    }
    if (previous < count && tf2_shm::wait(notification, deadline) == tf2_shm::WaitStatus::error) {
      throw std::runtime_error("Reader wait failed");
    }
  }
  return times;
}

bool measure(int argc, char ** argv)
{
  if (argc < 8) {throw std::invalid_argument("Run delivery_bench.py");}
  const std::string mode = argv[1], prefix = argv[2];
  const int hosts = std::stoi(argv[3]), hz = std::stoi(argv[4]), seconds = std::stoi(argv[5]);
  const bool relay = mode == "relay";
  if ((!relay && mode != "dds") || hosts < 2 || hosts > 4 || hz < 1 || hz > 10000 ||
    seconds < 1 || seconds > 120 || argc != 6 + hosts * (relay ? 2 : 1))
  {
    throw std::invalid_argument("Invalid delivery worker parameters");
  }
  std::vector<clockid_t> clocks;
  for (int i = 6; i < argc; ++i) {
    clockid_t clock{};
    if (clock_getcpuclockid(std::stoi(argv[i]), &clock)) {
      throw std::runtime_error("Listener or relay unavailable");
    }
    clocks.push_back(clock);
  }
  clocks.push_back(CLOCK_PROCESS_CPUTIME_ID);

  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "/tf:=/" + prefix + "/tf"});
  auto node = std::make_shared<rclcpp::Node>(prefix, options);
  tf2_shm_ros::BroadcasterOptions config;
  config.shm_namespace = prefix + "_0";
  config.mode = relay ? tf2_shm_ros::BroadcastMode::shm_only :
    tf2_shm_ros::BroadcastMode::shm_then_tf;
  tf2_shm_ros::TransformBroadcaster broadcaster(node, config);
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = "odom";
  tf.child_frame_id = "base";
  tf.transform.rotation.w = 1;
  auto send = [&](int id) {
      tf.transform.translation.x = id;
      const auto stamp = tf2_shm::monotonic_now_ns();
      tf.header.stamp.sec = stamp / 1000000000;
      tf.header.stamp.nanosec = stamp % 1000000000;
      broadcaster.sendTransform(tf);
      return (tf2_shm::monotonic_now_ns() - stamp) / 1000.0;
    };

  // Wait for the source reservation before the first write. Then send ID zero
  // until each destination really sees a sample, including after DDS discovery.
  const auto timeout = Clock::now() + 12s;
  std::vector<std::unique_ptr<tf2_shm::RingReader>> rings;
  for (int i = 0; i < hosts; ++i) {
    tf2_shm::BufferOptions space;
    space.shm_namespace = prefix + "_" + std::to_string(i);
    tf2_shm::Buffer buffer(space);
    tf2_shm::Buffer::FrameHistory info;
    for (;;) {
      if (!rclcpp::ok() || Clock::now() >= timeout) {
        throw std::runtime_error("Warm-up failed for " + space.shm_namespace);
      }
      if (i) {send(0);}
      if (buffer.frameHistory("base", info) == tf2_shm::Status::ok &&
        (i == 0 || info.history.retained)) {break;}
      std::this_thread::sleep_for(20ms);
    }
    const auto & frame = info.frame;
    rings.push_back(std::make_unique<tf2_shm::RingReader>(
        frame.shm_name, frame.shm_size, frame.id, frame.capacity, false));
  }

  const int count = hz * seconds;
  const auto start = Clock::now() + 200ms;
  const auto end = start + std::chrono::seconds(seconds);
  std::vector<std::future<Samples>> readers;
  for (const auto & ring : rings) {
    const auto & view = ring->view();
    readers.push_back(std::async(std::launch::async, receive, std::cref(view),
        view.header->latest.load() + 1, count, end + 1s));
  }
  Samples costs;
  costs.reserve(count);
  std::vector<double> usage(clocks.size());
  std::this_thread::sleep_until(start);
  for (size_t i = 0; i < clocks.size(); ++i) {usage[i] = cpu(clocks[i]);}
  constexpr auto second = std::chrono::nanoseconds(1s);
  int late = 0;
  for (int i = 0; i < count; ++i) {
    const auto due = start + i * second / hz;
    std::this_thread::sleep_until(due);
    if (Clock::now() >= due + second / hz) {++late;}
    costs.push_back(send(i + 1));
  }
  std::this_thread::sleep_until(end);
  const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
  for (size_t i = 0; i < clocks.size(); ++i) {
    usage[i] = 100 * (cpu(clocks[i]) - usage[i]) / elapsed;
  }
  const auto total = std::accumulate(usage.begin(), usage.end(), 0.0);
  std::sort(costs.begin(), costs.end());
  bool complete = true;
  for (int i = 0; i < hosts; ++i) {
    auto times = readers[i].get();
    if (times.size() != static_cast<size_t>(count)) {complete = false;}
    std::sort(times.begin(), times.end());
    std::cout << std::fixed << std::setprecision(2)
              << mode << ',' << hosts << ',' << hz << ',' << seconds << ',' << i << ','
              << count << ',' << times.size() << ',' << count - times.size() << ',' << late << ','
              << percentile(times, 0.50) << ',' << percentile(times, 0.95) << ','
              << percentile(times, 0.99) << ',' << times.back() << ','
              << percentile(costs, 0.50) << ',' << percentile(costs, 0.99) << ','
              << usage[i] << ',' << (relay ? usage[hosts + i] : 0.0) << ','
              << usage.back() << ',' << total << '\n';
  }
  return complete;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(0, nullptr);
  int result = 1;
  try {
    result = measure(argc, argv) ? 0 : 1;
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
  }
  rclcpp::shutdown();
  return result;
}
