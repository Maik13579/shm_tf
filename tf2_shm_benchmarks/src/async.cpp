// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Measure deferred ROS TF2 callbacks under a burst of pending requests.

#include <sys/resource.h>

#include <atomic>
#include <condition_variable>
#include <fstream>
#include <mutex>
#include <thread>
#include <type_traits>

#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/create_timer_ros.hpp>
#include <tf2_ros/qos.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "measure.hpp"
#include "tf2_shm_ros/buffer.hpp"

namespace
{
using namespace std::chrono_literals;
using bench::Clock;
using tf2_shm::Timestamp;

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

template<typename Timer = tf2_ros::CreateTimerROS>
auto make_timer(rclcpp::Node & node)
{
  auto base = node.get_node_base_interface();
  auto timers = node.get_node_timers_interface();
  if constexpr (std::is_constructible_v<Timer, decltype(base), decltype(timers)>) {
    return std::make_shared<Timer>(std::move(base), std::move(timers));
  } else {
    return std::make_shared<Timer>(
      typename Timer::RequiredInterfaces{std::move(base), std::move(timers)});
  }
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

unsigned thread_count()
{
  std::ifstream status("/proc/self/status");
  for (std::string line; std::getline(status, line);) {
    if (line.rfind("Threads:", 0) == 0) {return std::stoul(line.substr(8));}
  }
  throw std::runtime_error("could not read process thread count");
}

tf2_msgs::msg::TFMessage samples(unsigned links, Timestamp stamp)
{
  tf2_msgs::msg::TFMessage message;
  for (unsigned link = 0; link < links; ++link) {
    auto & transform = message.transforms.emplace_back();
    transform.header.stamp = rclcpp::Time(stamp);
    transform.header.frame_id = "map";
    transform.child_frame_id = bench::frame(link);
    transform.transform.translation.x = static_cast<double>(link);
    transform.transform.rotation.w = 1.0;
  }
  return message;
}

struct Wave
{
  std::atomic<Clock::duration::rep> sent{};
  std::mutex mutex;
  std::condition_variable ready;
  std::vector<double> latency;
  unsigned completed{}, errors{};

  explicit Wave(unsigned count) {latency.reserve(count);}

  void callback(const tf2_ros::TransformStampedFuture & future, Timestamp stamp, unsigned link)
  {
    const auto now = Clock::now();
    const auto start = sent.load(std::memory_order_acquire);
    bool valid = false;
    try {
      const auto & transform = future.get();
      valid = rclcpp::Time(transform.header.stamp).nanoseconds() == stamp &&
        std::abs(transform.transform.translation.x - static_cast<double>(link)) < 1e-12;
    } catch (const tf2::TransformException &) {
      // Count failures so the latency statistics cannot silently omit timeouts.
    }
    {
      std::lock_guard lock(mutex);
      if (valid && start != 0) {
        latency.push_back(bench::Ns(now - Clock::time_point(Clock::duration(start))).count());
      } else {
        ++errors;
      }
      ++completed;
    }
    ready.notify_one();
  }
};

template<typename Buffer>
void measure(Buffer & buffer, const rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr & tf,
  const std::string & mode, unsigned requests, unsigned links, unsigned waves, unsigned delay_ms)
{
  constexpr Timestamp step = 1000000;
  const auto initial = samples(links, step);
  const auto startup = Clock::now() + 5s;
  for (;;) {
    tf->publish(initial);
    const auto point = tf2::TimePoint(tf2::Duration(step));
    if (buffer.canTransform("map", bench::frame(links - 1), point, 0ns)) {break;}
    if (Clock::now() >= startup) {throw std::runtime_error("TF subscriber did not attach");}
    std::this_thread::sleep_for(10ms);
  }

  const auto idle = thread_count();
  unsigned peak = idle;
  bench::Measurements result(static_cast<std::size_t>(waves) * requests);
  result.start();
  for (unsigned wave = 0; wave < waves; ++wave) {
    const auto state = std::make_shared<Wave>(requests);
    const Timestamp base = step * (wave + 1);
    for (unsigned request = 0; request < requests; ++request) {
      const auto link = request % links;
      const auto stamp = base + request + 1;
      buffer.waitForTransform("map", bench::frame(link), tf2::TimePoint(tf2::Duration(stamp)), 2s,
        [state, stamp, link](const auto & future) {state->callback(future, stamp, link);});
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
    peak = std::max(peak, thread_count());
    auto message = samples(links, base + step);
    state->sent.store(Clock::now().time_since_epoch().count(), std::memory_order_release);
    tf->publish(message);
    std::unique_lock lock(state->mutex);
    if (!state->ready.wait_for(lock, 3s, [&] {return state->completed == requests;})) {
      throw std::runtime_error("async callbacks did not finish");
    }
    result.errors += state->errors;
    result.samples.insert(result.samples.end(), state->latency.begin(), state->latency.end());
  }
  result.end();
  rusage usage{};
  if (getrusage(RUSAGE_SELF, &usage) != 0) {throw std::runtime_error("getrusage failed");}
  bench::header();
  result.print(mode, links == 1 ? "async_one_link" : "async_many_links", 0, links, requests);
  std::cout << "idle_threads " << idle << " waiting_threads " << peak << " peak_rss_kib " <<
    usage.ru_maxrss << " elapsed_s " << result.elapsed << '\n';
  if (result.errors) {throw std::runtime_error("invalid or timed-out transform callbacks");}
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 7) {
    std::cerr << "usage: tf2_shm_async standard|shared NAMESPACE REQUESTS LINKS WAVES DELAY_MS\n";
    return 2;
  }
  rclcpp::init(0, nullptr);
  try {
    const std::string mode(argv[1]), ns(argv[2]), topic = "/" + ns + "/tf";
    const auto requests = std::stoul(argv[3]), links = std::stoul(argv[4]);
    const auto waves = std::stoul(argv[5]), delay = std::stoul(argv[6]);
    if (requests == 0 || requests > 128 || links == 0 || links > requests ||
      waves == 0 || waves > 10000 || delay > 1000)
    {
      throw std::invalid_argument("invalid benchmark request count, links, waves, or delay");
    }
    auto node = std::make_shared<rclcpp::Node>("tf2_shm_async_bench",
      rclcpp::NodeOptions().arguments({"--ros-args", "-r", "/tf:=" + topic}));
    auto tf = node->create_publisher<tf2_msgs::msg::TFMessage>(topic, tf2_ros::DynamicBroadcasterQoS());
    if (mode == "standard") {
      tf2_ros::Buffer buffer(node->get_clock());
      buffer.setCreateTimerInterface(make_timer(*node));
      tf2_ros::TransformListener listener(buffer, listener_node(node, 0), false);
      Spin spin(node);
      measure(buffer, tf, mode, requests, links, waves, delay);
    } else if (mode == "shared") {
      tf2_shm_ros::BufferOptions options;
      options.shm_namespace = ns;
      tf2_shm_ros::Buffer buffer(*node, options);
      Spin spin(node);
      measure(buffer, tf, mode, requests, links, waves, delay);
    } else {
      throw std::invalid_argument("unknown benchmark backend");
    }
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
