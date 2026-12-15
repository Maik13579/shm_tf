// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include <gz/transport/Node.hh>
#include <rclcpp/node.hpp>

#include <memory>

namespace tf2_shm_gz_bridge
{
class GzBridge final : public rclcpp::Node
{
public:
  explicit GzBridge(const rclcpp::NodeOptions & options);

private:
  struct Output;
  std::shared_ptr<Output> output_;
  // Destroy the transport subscriptions before releasing the output.
  gz::transport::Node transport_;
};
}  // namespace tf2_shm_gz_bridge
