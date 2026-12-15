// Adapted from robot_localization 4.0.0 EKF and UKF entry points for ROS 2 composition.
// SPDX-License-Identifier: BSD-3-Clause
/*
 * Copyright (c) 2018, Locus Robotics
 * Copyright (c) 2019, Steve Macenski
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above
 * copyright notice, this list of conditions and the following
 * disclaimer in the documentation and/or other materials provided
 * with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 * contributors may be used to endorse or promote products derived
 * from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include "filter.hpp"

#include "rclcpp_components/register_node_macro.hpp"

#include <type_traits>

namespace tf2_shm_robot_localization
{
// Hold the actual node by shared_ptr before calling the older initialize()
// implementation, which uses shared_from_this(). The container owns our executor.
template<class T>
class Component final
{
public:
  explicit Component(const rclcpp::NodeOptions & options)
  {
    // RosFilter uses arguments()[0] as its default node name. Keep the
    // container's ROS arguments, remaps, parameter overrides and IPC settings.
    auto args = options.arguments();
    constexpr bool is_ukf = std::is_same_v<T, robot_localization::Ukf>;
    args.insert(args.begin(), is_ukf ? "ukf_filter_node" : "ekf_filter_node");
    auto filter_options = options;
    filter_options.arguments(args);
    filter_ = std::make_shared<Filter<T>>(filter_options);
    if constexpr (is_ukf) {
      const double alpha = filter_->declare_parameter("alpha", 0.001);
      const double kappa = filter_->declare_parameter("kappa", 0.0);
      const double beta = filter_->declare_parameter("beta", 2.0);
      filter_->getFilter().setConstants(alpha, kappa, beta);
    }
#ifndef TF2_SHM_RL_LIFECYCLE
    filter_->initialize();
#endif
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface()
  {
    return filter_->get_node_base_interface();
  }

private:
  std::shared_ptr<Filter<T>> filter_;
};

using Ekf = Component<robot_localization::Ekf>;
using Ukf = Component<robot_localization::Ukf>;
}  // namespace tf2_shm_robot_localization

RCLCPP_COMPONENTS_REGISTER_NODE(tf2_shm_robot_localization::Ekf);
RCLCPP_COMPONENTS_REGISTER_NODE(tf2_shm_robot_localization::Ukf);
