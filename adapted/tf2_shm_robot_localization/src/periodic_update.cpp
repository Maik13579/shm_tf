// Adapted from robot_localization 4.0.0 src/ros_filter.cpp, RosFilter<T>::periodicUpdate.
// Changes route both final transforms through broadcast() and support older filter APIs.
// SPDX-License-Identifier: BSD-3-Clause
/*
 * Copyright (c) 2014, 2015, 2016 Charles River Analytics, Inc.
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

#include "robot_localization/ros_filter_utilities.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <iomanip>
#include <memory>
#include <utility>

namespace tf2_shm_robot_localization
{
template<class T>
void Filter<T>::update()
{
  // Wait for the filter to be enabled
  if (!this->enabled_) {
    RCLCPP_INFO_ONCE(
      this->get_logger(),
      "Filter is disabled. To enable it call the %s service",
      this->enable_filter_srv_->get_service_name());
    return;
  }

  rclcpp::Time cur_time = this->now();

  if (this->toggled_on_) {
    // Now we'll integrate any measurements we've received if requested,
    // and update angular acceleration.
    this->integrateMeasurements(cur_time);
#ifdef TF2_SHM_RL_DIFFERENTIATE
    this->differentiateMeasurements(cur_time);
#endif
  } else {
    // Clear out measurements since we're not currently processing new entries
    this->clearMeasurementQueue();

    // Reset last measurement time so we don't get a large time delta on toggle
    if (this->filter_.getInitializedStatus()) {
      this->filter_.setLastMeasurementTime(this->now());
    }
  }

  // Get latest state and publish it
  auto filtered_position = std::make_unique<nav_msgs::msg::Odometry>();

  bool corrected_data = false;

  if (this->getFilteredOdometryMessage(filtered_position.get())) {
    this->world_base_link_trans_msg_.header.stamp =
      static_cast<rclcpp::Time>(filtered_position->header.stamp) + this->tf_time_offset_;
    this->world_base_link_trans_msg_.header.frame_id =
      filtered_position->header.frame_id;
    this->world_base_link_trans_msg_.child_frame_id =
      filtered_position->child_frame_id;

    this->world_base_link_trans_msg_.transform.translation.x =
      filtered_position->pose.pose.position.x;
    this->world_base_link_trans_msg_.transform.translation.y =
      filtered_position->pose.pose.position.y;
    this->world_base_link_trans_msg_.transform.translation.z =
      filtered_position->pose.pose.position.z;
    this->world_base_link_trans_msg_.transform.rotation =
      filtered_position->pose.pose.orientation;

    // The filtered_position is the message containing the state and covariances:
    // nav_msgs Odometry
    if (!this->validateFilterOutput(filtered_position.get())) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Critical Error, NaNs were detected in the output state of the filter. "
        "This was likely due to poorly coniditioned process, noise, or sensor "
        "covariances.");
    }

    // If we're trying to publish with the same time stamp, it means that we had a measurement get
    // inserted into the filter history, and our state estimate was updated after it was already
    // published. As of ROS Noetic, TF2 will issue warnings whenever this occurs, so we make this
    // behavior optional. Just for safety, we also check for the condition where the last published
    // stamp is *later* than this stamp. This should never happen, but we should handle the case
    // anyway.
    corrected_data = (!this->permit_corrected_publication_ &&
      this->last_published_stamp_ >= filtered_position->header.stamp);

    // If the world_frame_id_ is the odom_frame_id_ frame, then we can just
    // send the transform. If the world_frame_id_ is the map_frame_id_ frame,
    // we'll have some work to do.
    if (this->publish_transform_ && !corrected_data) {
      if (filtered_position->header.frame_id == this->odom_frame_id_) {
        broadcast(this->world_base_link_trans_msg_);
      } else if (filtered_position->header.frame_id == this->map_frame_id_) {
        tf2::Transform world_base_link_trans;
        tf2::fromMsg(
          this->world_base_link_trans_msg_.transform,
          world_base_link_trans);

        tf2::Transform base_link_odom_trans;
#ifdef TF2_SHM_RL_ODOM_TIMEOUT
        bool can_transform_odom = robot_localization::ros_filter_utilities::lookupTransformSafe(
          this->tf_buffer_.get(),
          this->base_link_frame_id_,
          this->odom_frame_id_,
          filtered_position->header.stamp,
          this->tf_timeout_odom_bl_,
          base_link_odom_trans);

#else
        // Older filters compose with the latest odom transform.
        bool can_transform_odom = robot_localization::ros_filter_utilities::lookupTransformSafe(
          this->tf_buffer_.get(), this->base_link_frame_id_, this->odom_frame_id_,
          rclcpp::Time(0, 0, RCL_ROS_TIME), base_link_odom_trans);
#endif
        if (can_transform_odom) {
          /*
           * First, see these two references:
           * http://wiki.ros.org/tf/Overview/Using%20Published%20Transforms#lookupTransform
           * http://wiki.ros.org/geometry/CoordinateFrameConventions#Transform_Direction
           * We have a transform from map_frame_id_->base_link_frame_id_, but
           * it would actually transform a given pose from
           * base_link_frame_id_->map_frame_id_. We then used lookupTransformSafe,
           * whose second and third arguments are target frame and source frame, to
           * get a transform from base_link_frame_id_->odom_frame_id_.
           * However, this transform would actually transform data from
           * odom_frame_id_->base_link_frame_id_. Now imagine that we have a
           * position in the map_frame_id_ frame. First, we multiply it by the
           * inverse of the map_frame_id_->baseLinkFrameId, which will
           * transform that data from map_frame_id_ to base_link_frame_id_.
           * Now we want to go from base_link_frame_id_->odom_frame_id_, but
           * the transform we have takes data from
           * odom_frame_id_->base_link_frame_id_, so we need its inverse as
           * well. We have now transformed our data from map_frame_id_ to
           * odom_frame_id_. However, if we want other users to be able to do
           * the same, we need to broadcast the inverse of that entire
           * transform.
           */
          tf2::Transform map_odom_trans;
          map_odom_trans.mult(world_base_link_trans, base_link_odom_trans);

          geometry_msgs::msg::TransformStamped map_odom_trans_msg;
          map_odom_trans_msg.transform = tf2::toMsg(map_odom_trans);
          map_odom_trans_msg.header.stamp =
            static_cast<rclcpp::Time>(filtered_position->header.stamp) + this->tf_time_offset_;
          map_odom_trans_msg.header.frame_id = this->map_frame_id_;
          map_odom_trans_msg.child_frame_id = this->odom_frame_id_;

          broadcast(map_odom_trans_msg);
        } else {
          RCLCPP_ERROR_STREAM_SKIPFIRST_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            5000,
            "Could not obtain transform from " << this->odom_frame_id_ << "->" << this->base_link_frame_id_);
        }
      } else {
        RCLCPP_ERROR_STREAM(
          this->get_logger(),
          "Odometry message frame_id was " << filtered_position->header.frame_id <<
            ", expected " << this->map_frame_id_ << " or " << this->odom_frame_id_);
      }
    }

    // Retain the last published stamp so we can detect repeated transforms in future cycles
    this->last_published_stamp_ = filtered_position->header.stamp;

    // Fire off the position and the transform
    if (!corrected_data) {
      this->position_pub_->publish(std::move(filtered_position));
    }

    if (this->print_diagnostics_) {
      this->freq_diag_->tick();
    }
  }

  // Publish the acceleration if desired and filter is initialized
  auto filtered_acceleration = std::make_unique<geometry_msgs::msg::AccelWithCovarianceStamped>();
  if (!corrected_data && this->publish_acceleration_ &&
    this->getFilteredAccelMessage(filtered_acceleration.get()))
  {
    this->accel_pub_->publish(std::move(filtered_acceleration));
  }

  /* Diagnostics can behave strangely when playing back from bag
   * files and using simulated time, so we have to check for
   * time suddenly moving backwards as well as the standard
   * timeout criterion before publishing. */

  double diag_duration = (cur_time - this->last_diag_time_).nanoseconds();
  if (this->print_diagnostics_ &&
    (diag_duration >= this->diagnostic_updater_->getPeriod().nanoseconds() ||
    diag_duration < 0.0))
  {
    this->diagnostic_updater_->force_update();
    this->last_diag_time_ = cur_time;
  }

  // Clear out expired history data
  if (this->smooth_lagged_data_) {
    const rclcpp::Time last_measurement_time = this->filter_.getLastMeasurementTime();
    // Prevent accidental construction of a negative time point when running in
    // simulation mode. When not in simulation, this check should always be true
    // if we've received at least one measurement.
    if (last_measurement_time.nanoseconds() > this->history_length_.nanoseconds()) {
      this->clearExpiredHistory(last_measurement_time - this->history_length_);
    }
  }

  // Warn the user if the update took too long
  const double loop_elapsed = (this->now() - cur_time).seconds();
  if (loop_elapsed > 1. / this->frequency_) {
    RCLCPP_ERROR_STREAM(
      this->get_logger(),
      "Failed to meet update rate! Took " << std::setprecision(20) << loop_elapsed << "seconds. "
        "Try decreasing the rate, limiting sensor output frequency, or limiting the number of "
        "sensors.");
  }
}

template void Filter<robot_localization::Ekf>::update();
template void Filter<robot_localization::Ukf>::update();
}  // namespace tf2_shm_robot_localization
