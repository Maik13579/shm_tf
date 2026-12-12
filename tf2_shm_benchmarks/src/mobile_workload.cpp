// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Generate deterministic mobile-robot motion on independent TF branches.

#include "mobile_workload.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/qos.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

namespace bench
{
namespace
{
using Message = tf2_msgs::msg::TFMessage;

struct Edge
{
  const char * parent;
  const char * child;
  double x, y, z;
};

constexpr std::array fixed{
  Edge{"base_link", "lidar", 0.21, 0.0, 0.32},
  Edge{"base_link", "imu", 0.0, -0.02, 0.10},
  Edge{"base_link", "mast", -0.15, 0.0, 0.45},
  Edge{"camera_pan", "camera", 0.06, 0.0, 0.04},
};

struct DynamicEdge
{
  Edge edge;
  const char * role;
  unsigned divisor;
  double x_amplitude, yaw_amplitude, frequency;
};

constexpr std::array moving{
  DynamicEdge{{"map", "odom", 0.0, 0.0, 0.0}, "localization", 8, 0.08, 0.04, 0.5},
  DynamicEdge{{"odom", "base_link", 0.0, 0.0, 0.0}, "odometry", 2, 2.0, 1.0, 0.4},
  DynamicEdge{{"mast", "camera_pan", 0.0, 0.0, 0.12}, "joints", 1, 0.0, 0.75, 1.8},
  DynamicEdge{{"base_link", "left_wheel", 0.0, 0.25, 0.0}, "joints", 4, 0.0, 0.0, 5.0},
  DynamicEdge{{"base_link", "right_wheel", 0.0, -0.25, 0.0}, "joints", 4, 0.0, 0.0, 6.0},
};

geometry_msgs::msg::TransformStamped sample(const Edge & edge, const rclcpp::Time & stamp)
{
  geometry_msgs::msg::TransformStamped result;
  result.header.stamp = stamp;
  result.header.frame_id = edge.parent;
  result.child_frame_id = edge.child;
  result.transform.translation.x = edge.x;
  result.transform.translation.y = edge.y;
  result.transform.translation.z = edge.z;
  result.transform.rotation.w = 1.0;
  return result;
}

void publish_detections(const rclcpp::Node::SharedPtr & node,
  std::chrono::steady_clock::time_point start, double seconds)
{
  using namespace std::chrono_literals;
  auto publisher = node->create_publisher<Message>("/tf", tf2_ros::DynamicBroadcasterQoS());
  const auto stop = start + std::chrono::duration<double>(seconds);
  std::uint64_t detection_id = 0;
  auto timer = node->create_wall_timer(500ms, [&] {
      const auto now = std::chrono::steady_clock::now();
      if (now < start || now >= stop) {return;}
      const auto stamp = node->now();
      Message burst;
      for (unsigned i = 0; i < 4; ++i) {
        const auto child = "detection_" + std::to_string(detection_id++);
        burst.transforms.push_back(sample({"lidar", child.c_str(), 2.0, 0.4 * i, 0.2}, stamp));
      }
      // New observations appear during the run. Past IDs receive no further samples.
      publisher->publish(burst);
    });
  rclcpp::spin(node);
}
}  // namespace

void publish_mobile(const rclcpp::Node::SharedPtr & node, unsigned rate,
  const std::string & role, std::chrono::steady_clock::time_point start, double seconds)
{
  if (role == "perception") {
    publish_detections(node, start, seconds);
    return;
  }
  auto dynamic = node->create_publisher<Message>("/tf", tf2_ros::DynamicBroadcasterQoS());
  rclcpp::Publisher<Message>::SharedPtr statics;
  const auto initial = node->now();
  if (role == "joints") {
    statics = node->create_publisher<Message>("/tf_static", tf2_ros::StaticBroadcasterQoS());
    Message fixed_message;
    for (const auto & edge : fixed) {fixed_message.transforms.push_back(sample(edge, initial));}
    statics->publish(fixed_message);
  }

  const auto started = std::chrono::steady_clock::now();
  std::vector<rclcpp::TimerBase::SharedPtr> timers;
  for (const unsigned divisor : {1U, 2U, 4U, 8U}) {
    auto group = std::make_shared<Message>();
    std::vector<const DynamicEdge *> edges;
    for (const auto & edge : moving) {
      if (edge.divisor != divisor || edge.role != role) {continue;}
      edges.push_back(&edge);
      group->transforms.push_back(sample(edge.edge, initial));
    }
    if (edges.empty()) {continue;}
    const auto period = std::chrono::nanoseconds(1'000'000'000LL * divisor / rate);
    timers.push_back(node->create_wall_timer(period,
      [node, dynamic, started, group, edges = std::move(edges)] {
        const auto stamp = node->now();
        const double seconds = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - started).count();
        for (std::size_t i = 0; i < edges.size(); ++i) {
          const auto & edge = *edges[i];
          auto & transform = group->transforms[i];
          transform.header.stamp = stamp;
          const double phase = seconds * edge.frequency;
          transform.transform.translation.x = edge.edge.x + edge.x_amplitude * std::sin(phase);
          const double half_angle = edge.yaw_amplitude ? edge.yaw_amplitude * std::sin(phase) / 2 :
            phase / 2;
          // The wheels spin about Y, while localization, chassis, and camera rotate about Z.
          auto & rotation = transform.transform.rotation;
          (edge.yaw_amplitude ? rotation.z : rotation.y) = std::sin(half_angle);
          rotation.w = std::cos(half_angle);
        }
        dynamic->publish(*group);
      }));
  }
  if (timers.empty()) {throw std::invalid_argument("unknown mobile publisher role: " + role);}
  rclcpp::spin(node);
}

void print_mobile_capacities(unsigned capacity)
{
  for (const auto & edge : moving) {
    std::cout << "buffer.capacities." << edge.edge.child << ":=" << capacity / edge.divisor << '\n';
  }
}

const MobileQuery & mobile_query(std::size_t index)
{
  // Keep timed requests a few slow localization updates behind the live edge.
  static const std::array queries{
    MobileQuery{"map", "base_link"},
    MobileQuery{"map", "lidar", 24},
    MobileQuery{"odom", "camera", 24, 16},
    MobileQuery{"base_link", "right_wheel", 12},
  };
  return queries[index % queries.size()];
}
}  // namespace bench
