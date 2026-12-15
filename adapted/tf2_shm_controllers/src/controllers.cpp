// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include "odometry_writer.hpp"

// Some controller headers select their rolling mean implementation using these macros.
#ifndef TF2_SHM_CONTROL_V2
#include "rcpputils/version.h"
#include "omni_wheel_drive_controller/omni_wheel_drive_controller.hpp"
#endif
#include "ackermann_steering_controller/ackermann_steering_controller.hpp"
#include "bicycle_steering_controller/bicycle_steering_controller.hpp"
#include "diff_drive_controller/diff_drive_controller.hpp"
#include "mecanum_drive_controller/mecanum_drive_controller.hpp"
#include "tricycle_steering_controller/tricycle_steering_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

#include <array>
#include <memory>
#include <type_traits>

namespace tf2_shm_controllers
{
using controller_interface::CallbackReturn;
using controller_interface::return_type;
using Differential = diff_drive_controller::DiffDriveController;
using Mecanum = mecanum_drive_controller::MecanumDriveController;

// Keep all interfaces, command handling, limits and ROS publishers in the upstream plugin.
// Only an active controller should own the exclusive claim for its child frame.
template<class Base>
class WithRing : public Base
{
public:
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    const auto result = Base::on_activate(state);
    if (result == CallbackReturn::SUCCESS) {
      // Upstream has already resolved frame prefixes and namespaces at configuration.
      writer_ = OdometryWriter::create(*this->get_node(), odometry());
    }
    return result;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    writer_.reset();
    return Base::on_deactivate(state);
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override
  {
    writer_.reset();
    return Base::on_shutdown(state);
  }

  CallbackReturn on_error(const rclcpp_lifecycle::State & state) override
  {
    writer_.reset();
    return Base::on_error(state);
  }

protected:
  const nav_msgs::msg::Odometry & odometry() const
  {
#ifdef TF2_SHM_CONTROL_V2
    // Only read the immutable frame IDs at activation. The publisher owns this buffer.
    if constexpr (std::is_same_v<Base, Differential>) {
      return this->realtime_odometry_publisher_->msg_;
    } else {
      return this->rt_odom_state_publisher_->msg_;
    }
#else
    if constexpr (std::is_same_v<Base, Differential> ||
      std::is_same_v<Base, omni_wheel_drive_controller::OmniWheelDriveController>)
    {
      return this->odometry_message_;
    } else {
      return this->odom_state_msg_;
    }
#endif
  }

  std::shared_ptr<OdometryWriter> writer_;
};

template<class Base>
class ShmController final : public WithRing<Base>
{
public:
  return_type update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period) override
  {
#ifdef TF2_SHM_CONTROL_V2
    // Version 2 keeps the pose in the estimator even when the ROS publisher is busy.
    const auto result = Base::update_and_write_commands(time, period);
    if (result == return_type::OK && this->writer_) {
      auto & odom = this->odometry_;
      if constexpr (std::is_same_v<Base, Mecanum>) {
        this->writer_->insert(time, odom.getX(), odom.getY(), odom.getRz());
      } else {
        this->writer_->insert(time, odom.get_x(), odom.get_y(), odom.get_heading());
      }
    }
#else
    // An OK result alone can mean that feedback was unavailable. A new stamp
    // identifies a new sample even when the robot is stationary.
    const auto previous = this->odometry().header.stamp;
    const auto before = differential_pose();
    const auto result = Base::update_and_write_commands(time, period);
    if (result != return_type::OK || !this->writer_) {return result;}
    const auto & msg = this->odometry();
    if (previous != msg.header.stamp) {
      this->writer_->insert(msg);
    } else if constexpr (std::is_same_v<Base, Differential>) {
      // Some releases rate-limit ROS output independently of the estimator.
      // A changed pose proves that this cycle computed new odometry.
      const auto after = differential_pose();
      if (before != after) {
        this->writer_->insert(time, after[0], after[1], after[2]);
      }
    }
#endif
    return result;
  }

private:
  std::array<double, 3> differential_pose()
  {
    if constexpr (std::is_same_v<Base, Differential>) {
      auto & odom = this->odometry_;
      return {odom.getX(), odom.getY(), odom.getHeading()};
    }
    return {};
  }
};

#ifdef TF2_SHM_CONTROL_V2
// The 2.x differential controller predates the chainable interface.
class DiffDriveController final : public WithRing<Differential>
{
public:
  return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override
  {
    const auto result = Differential::update(time, period);
    if (result == return_type::OK && writer_) {
      writer_->insert(time, odometry_.getX(), odometry_.getY(), odometry_.getHeading());
    }
    return result;
  }
};
#else
using DiffDriveController = ShmController<Differential>;
using OmniWheelDriveController =
  ShmController<omni_wheel_drive_controller::OmniWheelDriveController>;
#endif
using MecanumDriveController = ShmController<Mecanum>;
using AckermannSteeringController =
  ShmController<ackermann_steering_controller::AckermannSteeringController>;
using BicycleSteeringController =
  ShmController<bicycle_steering_controller::BicycleSteeringController>;
using TricycleSteeringController =
  ShmController<tricycle_steering_controller::TricycleSteeringController>;
}  // namespace tf2_shm_controllers

#ifdef TF2_SHM_CONTROL_V2
PLUGINLIB_EXPORT_CLASS(tf2_shm_controllers::DiffDriveController,
  controller_interface::ControllerInterface);
#else
PLUGINLIB_EXPORT_CLASS(tf2_shm_controllers::DiffDriveController,
  controller_interface::ChainableControllerInterface);
PLUGINLIB_EXPORT_CLASS(tf2_shm_controllers::OmniWheelDriveController,
  controller_interface::ChainableControllerInterface);
#endif
PLUGINLIB_EXPORT_CLASS(tf2_shm_controllers::AckermannSteeringController,
  controller_interface::ChainableControllerInterface);
PLUGINLIB_EXPORT_CLASS(tf2_shm_controllers::BicycleSteeringController,
  controller_interface::ChainableControllerInterface);
PLUGINLIB_EXPORT_CLASS(tf2_shm_controllers::MecanumDriveController,
  controller_interface::ChainableControllerInterface);
PLUGINLIB_EXPORT_CLASS(tf2_shm_controllers::TricycleSteeringController,
  controller_interface::ChainableControllerInterface);
