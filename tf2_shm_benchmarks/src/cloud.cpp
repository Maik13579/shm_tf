// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Compare stamped PointCloud2 transforms using the same TF2 conversion.

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/qos.hpp>
#include <tf2_ros/transform_listener.hpp>
#if __has_include(<tf2_sensor_msgs/tf2_sensor_msgs.hpp>)
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#else
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#endif

#include <cmath>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <thread>

#include "measure.hpp"
#include "tf2_shm_ros/buffer.hpp"

namespace
{
using namespace std::chrono_literals;
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;

constexpr char source[] = "cloud_lidar";
constexpr char target[] = "cloud_map";
constexpr auto period = 10ms;
constexpr auto wait_timeout = 500ms;

enum class Scenario {fixed, dynamic, waiting};

Scenario scenario_from_name(const std::string & name)
{
  if (name == "static") {return Scenario::fixed;}
  if (name == "dynamic") {return Scenario::dynamic;}
  if (name == "waiting") {return Scenario::waiting;}
  throw std::invalid_argument("invalid cloud benchmark scenario");
}

tf2::TimePoint request_time(Scenario scenario)
{
  if (scenario == Scenario::fixed) {return tf2::TimePoint{1s};}
  const auto now = std::chrono::time_point_cast<tf2::Duration>(std::chrono::system_clock::now());
  // Keep the historical case behind the newest sample. A future stamp requires another update.
  return now + (scenario == Scenario::waiting ? 5ms : -100ms);
}

double translation_x(tf2::Duration stamp, tf2::Duration epoch)
{
  return 1.0 + std::chrono::duration<double>(stamp - epoch).count() * 0.25;
}

void publish_dynamic(tf2::Duration epoch)
{
  const auto node = std::make_shared<rclcpp::Node>("tf2_shm_cloud_publisher");
  using Message = tf2_msgs::msg::TFMessage;
  const auto publisher = node->create_publisher<Message>("/tf", tf2_ros::DynamicBroadcasterQoS());
  Message message;
  auto & sample = message.transforms.emplace_back();
  sample.header.frame_id = target;
  sample.child_frame_id = source;
  sample.transform.translation.y = -2.0;
  sample.transform.translation.z = 0.5;
  sample.transform.rotation.z = sample.transform.rotation.w = std::sqrt(0.5);
  auto timer = node->create_wall_timer(period, [&] {
      const auto now = node->now();
      sample.header.stamp = now;
      sample.transform.translation.x = translation_x(tf2::Duration(now.nanoseconds()), epoch);
      publisher->publish(message);
    });
  rclcpp::spin(node);
}

Cloud make_cloud(unsigned size)
{
  Cloud cloud;
  cloud.header.frame_id = source;
  cloud.header.stamp.sec = 1;
  cloud.height = 1;
  cloud.is_dense = true;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(4, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32,
    "z", 1, Field::FLOAT32, "intensity", 1, Field::FLOAT32);
  modifier.resize(size);
  sensor_msgs::PointCloud2Iterator<float> point(cloud, "x");
  for (unsigned i = 0; i < size; ++i, ++point) {
    point[0] = (i % 97) / 8.0F;
    point[1] = (i % 59) / 16.0F;
    point[2] = (i % 23) / 4.0F;
    point[3] = i % 251;
  }
  return cloud;
}

void verify(const Cloud & input, const Cloud & output, float offset_x)
{
  if (output.header.frame_id != target || output.header.stamp != input.header.stamp ||
    output.width != input.width || output.height != input.height ||
    output.fields != input.fields || output.point_step != input.point_step ||
    output.row_step != input.row_step || output.data.size() != input.data.size())
  {
    throw std::runtime_error("unexpected PointCloud2 header or layout");
  }
  sensor_msgs::PointCloud2ConstIterator<float> src(input, "x"), dst(output, "x");
  const auto close = [](float actual, float expected) {
      return std::abs(actual - expected) < 1e-5F;
    };
  for (; src != src.end(); ++src, ++dst) {
    // Both fixtures rotate 90 degrees about Z before translating the point.
    if (!close(dst[0], offset_x - src[1]) || !close(dst[1], src[0] - 2) ||
      !close(dst[2], src[2] + 0.5F) || dst[3] != src[3])
    {
      throw std::runtime_error("unexpected PointCloud2 coordinates or intensity");
    }
  }
}

void measure(tf2_ros::BufferInterface & buffer, const std::string & backend,
  Scenario scenario, tf2::Duration epoch, unsigned samples, const std::vector<unsigned> & sizes)
{
  const auto ready = scenario == Scenario::waiting ? Scenario::dynamic : scenario;
  const auto timeout = scenario == Scenario::waiting ? wait_timeout : 0ms;
  const auto deadline = bench::Clock::now() + 5s;
  while (!buffer.canTransform(target, source, request_time(ready), 0ns)) {
    if (bench::Clock::now() >= deadline) {throw std::runtime_error("TF publisher unavailable");}
    std::this_thread::sleep_for(10ms);
  }
  bench::header();
  bench::Measurements lookups(samples);
  lookups.start();
  for (unsigned i = 0; i < samples; ++i) {
    const auto stamp = request_time(scenario);
    const auto start = bench::Clock::now();
    (void)buffer.lookupTransform(target, source, stamp, timeout);
    lookups.record(start);
  }
  lookups.end();
  lookups.print(backend, "lookup_only", 0, 1);

  for (const auto size : sizes) {
    auto cloud = make_cloud(size);
    const auto prepare = [&] {
        const auto stamp = request_time(scenario);
        cloud.header.stamp = tf2_ros::toMsg(stamp);
        return stamp;
      };
    const auto stamp = prepare();
    if (scenario == Scenario::waiting && buffer.canTransform(target, source, stamp, 0ns)) {
      throw std::runtime_error("cloud wait fixture did not request a future sample");
    }
    const float expected_x = scenario == Scenario::fixed ? 1.0F :
      translation_x(stamp.time_since_epoch(), epoch);
    verify(cloud, buffer.transform(cloud, target, timeout), expected_x);
    if (scenario != Scenario::waiting) {
      for (unsigned i = 0; i < 10; ++i) {
        prepare();
        (void)buffer.transform(cloud, target, timeout);
      }
    }

    bench::Measurements clouds(samples);
    clouds.start();
    for (unsigned i = 0; i < samples; ++i) {
      if (scenario != Scenario::fixed) {prepare();}
      const auto start = bench::Clock::now();
      (void)buffer.transform(cloud, target, timeout);
      clouds.record(start);
    }
    clouds.end();
    clouds.print(backend, "cloud_" + std::to_string(size), 0, 1);
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
    if (args.size() == 3 && args[1] == "publish_dynamic") {
      publish_dynamic(tf2::Duration(std::stoll(args[2])));
      rclcpp::shutdown();
      return 0;
    }
    if (args.size() < 6 || (args[1] != "shared" && args[1] != "standard")) {
      throw std::invalid_argument(
              "usage: tf2_shm_cloud {shared|standard} SCENARIO EPOCH_NS SAMPLES POINTS...");
    }
    const auto scenario = scenario_from_name(args[2]);
    const tf2::Duration epoch(std::stoll(args[3]));
    const auto samples = std::stoul(args[4]);
    std::vector<unsigned> sizes;
    for (std::size_t i = 5; i < args.size(); ++i) {
      const auto size = std::stoul(args[i]);
      if (!size || size > 1'000'000) {throw std::invalid_argument("invalid cloud size");}
      sizes.push_back(size);
    }
    if (!samples || samples > 1'000'000) {throw std::invalid_argument("invalid sample count");}
    if (args[1] == "shared") {
      tf2_shm_ros::BufferOptions options;
      if (const auto * name = std::getenv("TF2_SHM_BENCH_NAMESPACE")) {options.shm_namespace = name;}
      tf2_shm_ros::Buffer buffer(options);
      measure(buffer, args[1], scenario, epoch, samples, sizes);
    } else {
      tf2_ros::Buffer buffer(std::make_shared<rclcpp::Clock>());
      tf2_ros::TransformListener listener(buffer);
      measure(buffer, args[1], scenario, epoch, samples, sizes);
    }
    rclcpp::shutdown();
  } catch (const std::exception & error) {
    std::cerr << "cloud benchmark: " << error.what() << '\n';
    if (rclcpp::ok()) {rclcpp::shutdown();}
    return 1;
  }
}
