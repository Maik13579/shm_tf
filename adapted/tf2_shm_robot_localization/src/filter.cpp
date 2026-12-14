// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include "filter.hpp"

#include "tf2_shm_ros/buffer.hpp"

#include <chrono>
#include <exception>
#include <string>

namespace tf2_shm_robot_localization
{
namespace
{
// Upstream lookupTransformSafe takes a concrete tf2_ros::Buffer pointer.
// Its timed virtual lookup is used for both the requested stamp and latest fallback.
class SharedBuffer final : public tf2_ros::Buffer
{
public:
  SharedBuffer(const rclcpp::Clock::SharedPtr & clock, const tf2_shm::BufferOptions & options)
  : tf2_ros::Buffer(clock), reader_(options) {}

  using tf2_ros::Buffer::lookupTransform;
  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const std::string & source,
    const tf2::TimePoint & time, tf2::Duration timeout) const override
  {
    return reader_.lookupTransform(target, source, time, timeout);
  }

  // Resetting one filter must not erase the graph shared by other readers.
  void clear() override {reader_.clear();}

private:
  tf2_shm_ros::Buffer reader_;
};
}  // namespace

template<class T>
Filter<T>::Filter(const rclcpp::NodeOptions & options)
: Base(options)
{
  options_.domain_id = this->get_node_base_interface()->get_context()->get_domain_id();
  options_.shm_namespace = this->declare_parameter("common.shm_namespace", options_.shm_namespace);
  options_.shm_prefix = this->declare_parameter("common.shm_prefix", options_.shm_prefix);
  mirror_ = this->declare_parameter("ros.publish_dynamic", true);
}

template<class T>
void Filter<T>::replace_buffer()
{
  // RosFilter starts a listener thread in its constructor. Tear it down after
  // upstream setup, before processing measurements, not while its executor
  // is starting. The listener must be destroyed before its referenced buffer.
  auto reader = std::make_unique<SharedBuffer>(this->get_clock(), options_);
  this->tf_listener_.reset();
  this->tf_buffer_ = std::move(reader);
}

template<class T>
void Filter<T>::replace_timer()
{
  // This runs before spin or inside the mutually exclusive activation callback.
  // Replace the single upstream timer using the same clock, period and group.
  this->timer_->cancel();
  if (this->publish_transform_) {writers_.emplace(options_);}
  if (!mirror_ || !this->publish_transform_) {this->world_transform_broadcaster_.reset();}
  const std::chrono::duration<double> period{1.0 / this->frequency_};
  auto base = this->get_node_base_interface();
  this->timer_ = rclcpp::GenericTimer<rclcpp::VoidCallbackType>::make_shared(
    this->get_clock(), std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    [this] {update();}, base->get_context());
  this->get_node_timers_interface()->add_timer(this->timer_, base->get_default_callback_group());
}

#ifdef TF2_SHM_RL_LIFECYCLE
template<class T>
typename Filter<T>::CallbackReturn Filter<T>::on_configure(const rclcpp_lifecycle::State & state)
{
  const auto result = Base::on_configure(state);
  if (result == CallbackReturn::SUCCESS) {replace_buffer();}
  return result;
}

template<class T>
typename Filter<T>::CallbackReturn Filter<T>::on_activate(const rclcpp_lifecycle::State & state)
{
  const auto result = Base::on_activate(state);
  if (result == CallbackReturn::SUCCESS) {replace_timer();}
  return result;
}

template<class T>
typename Filter<T>::CallbackReturn Filter<T>::on_deactivate(const rclcpp_lifecycle::State & state)
{
  const auto result = Base::on_deactivate(state);
  writers_.reset();
  return result;
}

template<class T>
typename Filter<T>::CallbackReturn Filter<T>::on_shutdown(const rclcpp_lifecycle::State & state)
{
  const auto result = Base::on_shutdown(state);
  writers_.reset();
  return result;
}
#else
template<class T>
void Filter<T>::initialize()
{
  Base::initialize();
  replace_buffer();
  replace_timer();
}
#endif

template<class T>
void Filter<T>::broadcast(const geometry_msgs::msg::TransformStamped & transform)
{
  const auto & parent = transform.header.frame_id;
  const auto & child = transform.child_frame_id;
  const auto & p = transform.transform.translation;
  const auto & q = transform.transform.rotation;
  const auto & stamp = transform.header.stamp;
  // The cache claims a DirectRingWriter on first use and retries stale handles.
  // A missing reservation must not suppress regular ROS TF or filtered odometry.
  try {
    const auto status = writers_->insert(parent, child,
      static_cast<tf2_shm::Timestamp>(stamp.sec) * 1000000000 + stamp.nanosec,
      {{q.w, q.x, q.y, q.z}, {p.x, p.y, p.z}});
    if (!status || (*status != tf2_shm::InsertStatus::accepted &&
      *status != tf2_shm::InsertStatus::duplicate))
    {
      RCLCPP_WARN_THROTTLE(this->get_logger(), warning_clock_, 5000,
        "Cannot write %s -> %s to shared memory (check listener, reservation, ownership and stamp)",
        parent.c_str(), child.c_str());
    }
  } catch (const std::exception & error) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), warning_clock_, 5000,
      "Cannot write %s -> %s to shared memory: %s", parent.c_str(), child.c_str(), error.what());
  }
  if (mirror_) {this->world_transform_broadcaster_->sendTransform(transform);}
}

template class Filter<robot_localization::Ekf>;
template class Filter<robot_localization::Ukf>;
}  // namespace tf2_shm_robot_localization
