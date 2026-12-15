// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// One process per ROS node. The runner supplies a common steady-clock window.
#include "measure.hpp"
#include <rclcpp/rclcpp.hpp>
#include <thread>

#ifdef BENCH_direct
#include <tf2_shm_ros/buffer.hpp>
#elif defined(BENCH_service)
#include <tf2_shm_client/buffer_client.hpp>
#endif

using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  if (argc != 7) {return 2;}
  rclcpp::init(argc, argv);
  const std::string name = argv[1], workload = argv[2];
  const int count = std::stoi(argv[3]), hz = std::stoi(argv[4]);
  const bench::Clock::time_point start{std::chrono::nanoseconds(std::stoll(argv[5]))};
  auto node = std::make_shared<rclcpp::Node>(argv[6]);
#ifdef BENCH_direct
  tf2_shm::BufferOptions options;
  options.shm_namespace = name;
  tf2_shm_ros::Buffer buffer(*node, options);
#elif defined(BENCH_service)
  tf2_shm_client::BufferClient buffer(node, name);
  if (!buffer.waitForServer(5s)) {throw std::runtime_error("Provider unavailable");}
#endif
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin([&] {executor.spin();});
  int status = 0;
  try {
    auto lookup = [&]() -> double {
#ifdef BENCH_empty
        return 0;
#else
        if (workload == "latest") {
          return buffer.lookupTransform("bench_0", "bench_8", tf2::TimePointZero)
                 .transform.translation.x;
        }
        const auto now = tf2::TimePoint(std::chrono::nanoseconds(node->now().nanoseconds()));
        if (workload == "waiting") {
          return buffer.lookupTransform("bench_0", "bench_8", now + 5ms, 500ms)
                 .transform.translation.x;
        }
        return buffer.lookupTransform("bench_1", now - 100ms, "bench_8", now - 150ms,
                 "bench_0").transform.translation.x;
#endif
      };
    for (;;) {
      try {
        lookup();
        break;
      } catch (const std::exception &) {
        if (bench::Clock::now() >= start) {throw;}
        std::this_thread::sleep_for(20ms);
      }
    }
    bench::Measurements result(count);
    if (bench::Clock::now() >= start) {throw std::runtime_error("Client started late");}
    std::this_thread::sleep_until(start);
    result.start();
    for (int i = 0; i < count; ++i) {
      std::this_thread::sleep_until(start +
        std::chrono::nanoseconds(1'000'000'000LL * i / hz));
      const auto begin = bench::Clock::now();
      if (begin >= start + std::chrono::nanoseconds(1'000'000'000LL * (i + 1) / hz)) {continue;}
      try {
        result.checksum += lookup();
      } catch (const std::exception &) {
        ++result.errors;
      }
      result.record(begin);
    }
    std::this_thread::sleep_until(start + std::chrono::nanoseconds(1'000'000'000LL * count / hz));
    result.end();
    bench::header();
    result.print("lookup", workload, 128, 8);
    if (result.samples.empty()) {status = 1;}
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    status = 1;
  }
  executor.cancel();
  spin.join();
  rclcpp::shutdown();
  return status;
}
