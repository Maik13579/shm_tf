// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include <rclcpp/node.hpp>

#include <chrono>
#include <cstddef>
#include <string>

namespace bench
{
struct MobileQuery
{
  std::string target;
  std::string source;
  unsigned source_lag_ticks{};
  unsigned target_lag_ticks{};
};

/// Publish one subsystem of a branching mobile-robot graph.
void publish_mobile(const rclcpp::Node::SharedPtr & node, unsigned rate,
  const std::string & role, std::chrono::steady_clock::time_point start, double seconds);

/// Print listener parameter overrides, giving each dynamic ring a similar time horizon.
void print_mobile_capacities(unsigned capacity);

/// Cycle through navigation, sensor-at-capture, time travel, and local wheel lookups.
const MobileQuery & mobile_query(std::size_t index);
}  // namespace bench
