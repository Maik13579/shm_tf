// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Generate a common TF workload and measure ROS lookup backends.

#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/buffer_client.hpp>
#include <tf2_ros/buffer_server.hpp>
#include <tf2_ros/qos.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <cmath>
#include <cstdlib>
#include <functional>
#include <thread>

#include "measure.hpp"
#include "mobile_workload.hpp"
#include "tf2_shm_ros/buffer.hpp"

namespace
{
using namespace std::chrono_literals;
using bench::Clock;
using tf2_shm::Timestamp;

// Pass the node itself to the grouped-interface constructor on newer TF2 versions.
template<typename Listener = tf2_ros::TransformListener>
auto listener_node(const rclcpp::Node::SharedPtr & node, int)
-> typename Listener::RequiredInterfaces
{
  return typename Listener::RequiredInterfaces{*node};
}

template<typename Listener = tf2_ros::TransformListener>
const rclcpp::Node::SharedPtr & listener_node(const rclcpp::Node::SharedPtr & node, long)
{
  return node;
}

struct Spin
{
  rclcpp::executors::SingleThreadedExecutor executor;
  std::thread thread;

  explicit Spin(const rclcpp::Node::SharedPtr & node)
  {
    executor.add_node(node);
    thread = std::thread([this] {executor.spin();});
  }

  ~Spin()
  {
    executor.cancel();
    thread.join();
  }
};

geometry_msgs::msg::TransformStamped sample(const rclcpp::Time & time, int child, double x)
{
  geometry_msgs::msg::TransformStamped result;
  result.header.stamp = time;
  result.header.frame_id = bench::frame(child - 1);
  result.child_frame_id = bench::frame(child);
  result.transform.translation.x = x;
  result.transform.rotation.w = 1.0;
  return result;
}

void publish(const rclcpp::Node::SharedPtr & node, unsigned depth, unsigned rate)
{
  using Message = tf2_msgs::msg::TFMessage;
  auto tf = node->create_publisher<Message>("/tf", tf2_ros::DynamicBroadcasterQoS());
  auto fixed = node->create_publisher<Message>("/tf_static", tf2_ros::StaticBroadcasterQoS());
  Message dynamic_message, static_message;
  const auto initial = node->now();
  for (unsigned i = 1; i <= depth; ++i) {
    auto & message = i % 3 == 0 ? static_message : dynamic_message;
    message.transforms.push_back(sample(initial, i, 0.1 * i));
  }
  fixed->publish(static_message);
  const auto period = std::chrono::nanoseconds(1000000000U / rate);
  std::uint64_t tick = 0;
  auto timer = node->create_wall_timer(period, [&] {
      const auto now = node->now();
      double x = 0.0001 * ++tick;
      for (auto & sample : dynamic_message.transforms) {
        sample.header.stamp = now;
        sample.transform.translation.x = x;
        x += 0.1;
      }
      tf->publish(dynamic_message);
    });
  rclcpp::spin(node);
}

tf2::TimePoint point(Timestamp time)
{
  return tf2::TimePoint(tf2::Duration(time));
}

struct Observation {double x; Timestamp stamp;};

Observation observation(const geometry_msgs::msg::TransformStamped & response)
{
  return {response.transform.translation.x, static_cast<Timestamp>(response.header.stamp.sec) *
    1000000000 + response.header.stamp.nanosec};
}

void run_client(const rclcpp::Node::SharedPtr & node, const std::string & mode,
  unsigned depth, unsigned rate, unsigned capacity, double seconds, const std::string & workload,
  unsigned lookup_rate, unsigned readers, Timestamp common_start_ns, unsigned reader_index)
{
  const bool rate_sweep = common_start_ns > 0;
  constexpr auto report_limit = 1000000U;
  if (!std::isfinite(seconds) || seconds <= 0 ||
    (rate_sweep && (!lookup_rate || lookup_rate > 1000000U || reader_index >= readers ||
    seconds * lookup_rate < 1 || seconds * lookup_rate > report_limit)))
  {
    throw std::invalid_argument("invalid benchmark duration, rate, or reader index");
  }
  using Lookup = std::function<Observation(
      const std::string &, const std::string &, Timestamp, Timestamp)>;
  const bool mobile = workload == "mobile";
  const auto origin = mobile ? "map" : bench::frame(0);
  const auto source = mobile ? "camera" : bench::frame(depth);
  const std::string target = workload == "advanced" ? bench::frame(1) : origin;
  const auto history = tf2::Duration(static_cast<Timestamp>(capacity - 1) * 1000000000 / rate);
  const auto process_startup = Clock::now();
  std::unique_ptr<tf2_ros::Buffer> standard;
  std::unique_ptr<tf2_ros::TransformListener> listener;
  std::unique_ptr<tf2_shm::Buffer> shared;
  std::unique_ptr<tf2_ros::BufferClient> action;
  Lookup lookup;
  if (mode == "standard") {
    standard = std::make_unique<tf2_ros::Buffer>(node->get_clock(), history);
    listener = std::make_unique<tf2_ros::TransformListener>(*standard, listener_node(node, 0), true);
    lookup = [&](const std::string & to, const std::string & from,
        Timestamp target_time, Timestamp source_time) {
        return observation(target_time ?
          standard->lookupTransform(to, point(target_time), from, point(source_time), origin) :
          standard->lookupTransform(to, from, point(source_time)));
      };
  } else if (mode == "shared") {
    tf2_shm::BufferOptions options;
    if (const auto * name = std::getenv("TF2_SHM_BENCH_NAMESPACE")) {options.shm_namespace = name;}
    shared = std::make_unique<tf2_shm::Buffer>(options);
    lookup = [&](const std::string & to, const std::string & from,
        Timestamp target_time, Timestamp source_time) {
        const auto result = target_time ?
          shared->lookupTransform(to, target_time, from, source_time, origin) :
          shared->lookupTransform(to, from, source_time);
        if (!result) {throw std::runtime_error(tf2_shm::describe(result.status));}
        return Observation{result.pose.translation.x(), result.timestamp};
      };
  } else if (mode == "action") {
    action = std::make_unique<tf2_ros::BufferClient>(node, "/tf_shm_bench_lookup", 1000.0);
    if (!action->waitForServer(10s)) {throw std::runtime_error("TF2 BufferServer unavailable");}
    lookup = [&](const std::string & to, const std::string & from,
        Timestamp target_time, Timestamp source_time) {
        return observation(target_time ?
          action->lookupTransform(to, point(target_time), from, point(source_time), origin, 0ns) :
          action->lookupTransform(to, from, point(source_time), 0ns));
      };
  } else {
    throw std::invalid_argument("client mode must be standard, shared or action");
  }
  std::unique_ptr<Spin> spin;
  if (node) {spin = std::make_unique<Spin>(node);}
  const auto deadline = Clock::now() + 10s;
  Timestamp first = 0;
  while (!first) {
    try {
      first = lookup(origin, source, 0, 0).stamp;
    } catch (const std::runtime_error &) {
      if (Clock::now() >= deadline) {throw;}
      std::this_thread::sleep_for(20ms);
    }
  }
  bench::header();
  bench::Measurements startup(1);
  startup.elapsed = std::chrono::duration<double>(Clock::now() - process_startup).count();
  startup.samples.push_back(1e9 * startup.elapsed);
  startup.print(mode, "startup_first_success", capacity, depth, readers);

  // Let all backends accumulate the same requested age before sampling.
  const auto age = workload == "recent" ? 300000000LL / rate :
    std::min<Timestamp>(history.count() / 4, 500000000);
  std::this_thread::sleep_for(std::chrono::nanoseconds(std::max<Timestamp>(age * 2, 200000000)));
  bench::Measurements runs(std::min(lookup_rate ? lookup_rate * seconds : report_limit, 1000000.0));
  const auto limit = std::chrono::duration<double>(seconds);
  const auto interval = std::chrono::nanoseconds(lookup_rate ? 1000000000U / lookup_rate : 0U);
  const auto current_stamp = [] {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    };
  const auto measure = [&](Clock::time_point begin) {
      try {
        Timestamp target_time = 0, source_time = 0;
        const std::string * to = &target, * from = &source;
        if (mobile) {
          const auto & query = bench::mobile_query(runs.samples.size());
          to = &query.target;
          from = &query.source;
          if (query.source_lag_ticks) {
            const auto now = current_stamp();
            source_time = now - 1'000'000'000LL * query.source_lag_ticks / rate;
            if (query.target_lag_ticks) {
              target_time = now - 1'000'000'000LL * query.target_lag_ticks / rate;
            }
          }
        } else if (workload != "latest") {
          const auto now = current_stamp();
          source_time = now - std::max<Timestamp>(age, 2000000000LL / rate);
          if (workload == "advanced") {target_time = now - 1500000000LL / rate;}
        }
        runs.checksum += lookup(*to, *from, target_time, source_time).x;
      } catch (const std::exception &) {
        ++runs.errors;
      }
      runs.record(begin);
    };
  if (rate_sweep) {
    // Use the runner's Linux monotonic clock and stagger clients within one request interval.
    const Clock::time_point common_start{std::chrono::nanoseconds(common_start_ns)};
    if (Clock::now() >= common_start) {
      throw std::runtime_error("client was not ready before the rate sweep window");
    }
    auto next = common_start + interval * reader_index / readers;
    const auto end = next + interval * static_cast<Timestamp>(seconds * lookup_rate);
    std::this_thread::sleep_until(next);
    runs.start();
    while (next < end) {
      const auto begin = Clock::now();
      if (begin >= end) {break;}
      if (begin < next) {
        std::this_thread::sleep_until(next);
        continue;
      }
      // Discard expired slots instead of batching requests after a slow lookup or a scheduler stall.
      next += interval * ((begin - next) / interval + 1);
      measure(begin);
    }
    std::this_thread::sleep_until(end);
  } else {
    runs.start();
    for (auto schedule = runs.started;
      Clock::now() - runs.started < limit && runs.samples.size() < report_limit;)
    {
      measure(Clock::now());
      if (lookup_rate) {
        schedule += interval;
        std::this_thread::sleep_until(schedule);
      }
    }
  }
  runs.end();
  runs.print(mode, workload, capacity, depth, readers);
  if (runs.samples.empty() || (!rate_sweep && runs.errors == runs.samples.size())) {
    throw std::runtime_error("no successful lookup measurements");
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    const bool native = argc > 1 && (std::string(argv[1]) == "shared" ||
      std::string(argv[1]) == "native_publisher" || std::string(argv[1]) == "mobile_capacities");
    if (!native) {rclcpp::init(argc, argv);}
    const auto args = native ? std::vector<std::string>(argv, argv + argc) :
      rclcpp::remove_ros_arguments(argc, argv);
    if (args.size() < 5) {
      throw std::invalid_argument(
              "usage: tf2_shm_system MODE DEPTH PUBLISH_HZ CAPACITY "
              "[SECONDS WORKLOAD LOOKUP_HZ READERS [START_NS READER_INDEX]]");
    }
    const auto & mode = args[1];
    const unsigned depth = std::stoul(args[2]);
    const unsigned rate = std::stoul(args[3]);
    const unsigned capacity = std::stoul(args[4]);
    if (depth < 2 || !rate || rate > 1000000 || !tf2_shm::valid_capacity(capacity)) {
      throw std::invalid_argument("invalid depth, publish rate or capacity");
    }
    if (mode == "mobile_capacities") {
      if (capacity < 64) {throw std::invalid_argument("mobile capacity must be at least 64");}
      bench::print_mobile_capacities(capacity);
      return 0;
    }
    rclcpp::Node::SharedPtr node;
    if (mode == "mobile_publisher") {
      if (args.size() != 8) {throw std::invalid_argument("mobile publisher needs ROLE START_NS SECONDS");}
      node = std::make_shared<rclcpp::Node>("tf2_shm_bench_" + args[5]);
    } else if (!native) {
      node = std::make_shared<rclcpp::Node>("tf2_shm_bench_" + mode);
    }
    if (mode == "native_publisher") {
      tf2_shm::WriterOptions options;
      options.default_capacity = capacity;
      if (const auto * name = std::getenv("TF2_SHM_BENCH_NAMESPACE")) {options.shm_namespace = name;}
      tf2_shm::GraphWriter writer(options);
      const auto seconds = args.size() > 5 ? std::stod(args[5]) : 10.0;
      const auto end = Clock::now() + std::chrono::duration<double>(seconds);
      const auto interval = std::chrono::nanoseconds(1000000000U / rate);
      for (auto next = Clock::now(); next < end; next += interval) {
        const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count();
        for (unsigned child = 1; child <= depth; ++child) {
          const bool fixed = child % 3 == 0;
          writer.insert(bench::frame(child - 1), bench::frame(child), now,
            {Eigen::Quaterniond::Identity(), Eigen::Vector3d(static_cast<double>(child), 0, 0)},
            fixed);
        }
        writer.heartbeat();
        std::this_thread::sleep_until(next + interval);
      }
    } else if (mode == "publisher") {
      publish(node, depth, rate);
    } else if (mode == "mobile_publisher") {
      bench::publish_mobile(node, rate, args[5], Clock::time_point{std::chrono::nanoseconds(
          std::stoll(args[6]))}, std::stod(args[7]));
    } else if (mode == "server") {
      tf2_ros::Buffer buffer(node->get_clock(), std::chrono::nanoseconds(
          static_cast<Timestamp>(capacity - 1) * 1000000000 / rate));
      tf2_ros::TransformListener listener(buffer, listener_node(node, 0), true);
      tf2_ros::BufferServer server(buffer, node, "/tf_shm_bench_lookup");
      rclcpp::spin(node);
    } else {
      run_client(node, mode, depth, rate, capacity, args.size() > 5 ? std::stod(args[5]) : 3.0,
        args.size() > 6 ? args[6] : "latest", args.size() > 7 ? std::stoul(args[7]) : 1000,
        args.size() > 8 ? std::stoul(args[8]) : 1,
        args.size() > 9 ? std::stoll(args[9]) : 0, args.size() > 10 ? std::stoul(args[10]) : 0);
    }
    if (rclcpp::ok()) {rclcpp::shutdown();}
  } catch (const std::exception & error) {
    std::cerr << "system benchmark: " << error.what() << '\n';
    if (rclcpp::ok()) {rclcpp::shutdown();}
    return 1;
  }
}
