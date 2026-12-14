// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include "robot_localization/ros_filter_types.hpp"
#include "tf2_shm_core/buffer.hpp"
#include "tf2_shm_core/detail/direct_writer_cache.hpp"

#include <memory>
#include <optional>

namespace tf2_shm_robot_localization
{
// Keep the stock measurement callbacks and estimator. Only the TF backend and
// the timer callback differ. RosFilter::periodicUpdate is not virtual.
template<class T>
class Filter final : public robot_localization::RosFilter<T>
{
public:
  using Base = robot_localization::RosFilter<T>;
  explicit Filter(const rclcpp::NodeOptions & options);

#ifdef TF2_SHM_RL_LIFECYCLE
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;
#else
  void initialize();
#endif

private:
  void replace_buffer();
  void replace_timer();
  void update();
  void broadcast(const geometry_msgs::msg::TransformStamped & transform);

  tf2_shm::BufferOptions options_;
  bool mirror_;
  std::optional<tf2_shm::detail::DirectWriterCache> writers_;
  rclcpp::Clock warning_clock_{RCL_STEADY_TIME};
};
}  // namespace tf2_shm_robot_localization
