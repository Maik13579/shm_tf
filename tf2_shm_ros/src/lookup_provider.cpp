// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Defer service responses until the shared buffer completes the lookup.

#include "buffer_internal.hpp"

#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_shm_interfaces/msg/buffer_status.hpp>
#include <tf2_shm_interfaces/srv/can_transform.hpp>
#include <tf2_shm_interfaces/srv/can_transform_full.hpp>
#include <tf2_shm_interfaces/srv/lookup_transform.hpp>
#include <tf2_shm_interfaces/srv/lookup_transform_full.hpp>

#include <cmath>
#include <functional>
#include <map>
#include <optional>
#include <type_traits>

namespace tf2_shm_ros
{
namespace
{
using namespace std::chrono_literals;
namespace srv = tf2_shm_interfaces::srv;
using Status = tf2_shm_interfaces::msg::BufferStatus;
using Transform = geometry_msgs::msg::TransformStamped;
using Future = tf2_ros::TransformStampedFuture;
using Reply = std::function<void(uint8_t, const std::string &, const Transform *)>;

template<class Time>
tf2::Duration duration(const Time & time)
{
  if (time.sec < 0 || time.nanosec >= 1000000000U) {
    throw tf2::InvalidArgumentException("Expected a nonnegative, normalized ROS time or duration");
  }
  return std::chrono::seconds(time.sec) + std::chrono::nanoseconds(time.nanosec);
}

void validate(const std::string & frame)
{
  if (!detail::valid_name(frame) || frame.size() >= tf2_shm::frame_name_bytes ||
    frame.find('\0') != std::string::npos)
  {
    throw tf2::InvalidArgumentException("Invalid TF frame name");
  }
}

uint8_t code(const std::exception & e)
{
  if (dynamic_cast<const tf2::InvalidArgumentException *>(&e)) {return Status::INVALID_ARGUMENT;}
  if (dynamic_cast<const tf2::TimeoutException *>(&e)) {return Status::TIMEOUT;}
  if (dynamic_cast<const tf2::ConnectivityException *>(&e)) {return Status::CONNECTIVITY_ERROR;}
  if (dynamic_cast<const tf2::ExtrapolationException *>(&e)) {return Status::EXTRAPOLATION_ERROR;}
  if (dynamic_cast<const tf2::LookupException *>(&e)) {return Status::LOOKUP_ERROR;}
  if (dynamic_cast<const tf2::TransformException *>(&e)) {return Status::TRANSFORM_ERROR;}
  return Status::INTERNAL_ERROR;
}

struct Query
{
  std::string target, source, fixed;
  tf2::TimePoint source_time, target_time;
  tf2::Duration timeout;

  template<class Request>
  explicit Query(const Request & request)
  : target(request.target_frame), source(request.source_frame), timeout(duration(request.timeout))
  {
    validate(target);
    validate(source);
    if constexpr (std::is_same_v<Request, srv::LookupTransform::Request> ||
      std::is_same_v<Request, srv::CanTransform::Request>)
    {
      source_time = tf2::TimePoint(duration(request.time));
    } else {
      fixed = request.fixed_frame;
      validate(fixed);
      source_time = tf2::TimePoint(duration(request.source_time));
      target_time = tf2::TimePoint(duration(request.target_time));
    }
  }
};

struct Pending
{
  Reply reply;
  std::optional<Future> future;
};

// All service callbacks and Buffer completions use the node's mutually exclusive
// default group. A clock jump may arrive on another thread, so only signal it there.
class Requests : public std::enable_shared_from_this<Requests>
{
public:
  Requests(rclcpp::Node & node, BufferOptions options, size_t limit, tf2::Duration timeout)
  : buffer_(node, options), limit_(limit), max_timeout_(timeout) {}

  rclcpp::JumpHandler::SharedPtr watch_clock(rclcpp::Node & node)
  {
    const auto weak = weak_from_this();
    dispatch_ = node.create_wall_timer(1ns, [weak] {
        if (auto self = weak.lock()) {
          self->dispatch_->cancel();
          self->check_clock();
        }
      });
    dispatch_->cancel();
    rcl_jump_threshold_t threshold{};
    threshold.min_backward.nanoseconds = -1;
    threshold.on_clock_change = true;
    return node.get_clock()->create_jump_callback(nullptr, [weak](const rcl_time_jump_t &) {
        if (auto self = weak.lock()) {
          self->reset_ = true;
          self->dispatch_->reset();
        }
      }, threshold);
  }

  ~Requests()
  {
    cancel_all(Status::SHUTTING_DOWN, "Lookup provider shutting down");
  }

  void submit(const Query & q, const Reply & reply)
  {
    const auto start = std::chrono::steady_clock::now();
    check_clock();
    if (q.timeout > max_timeout_) {
      throw tf2::InvalidArgumentException("Timeout exceeds requests.max_timeout_seconds");
    }
    // Preserve the actual error for zero-time queries and serve ready lookups
    // even when every deferred slot is occupied. No futures on the fast path.
    auto & reader = buffer_.native();
    const auto source = q.source_time.time_since_epoch().count();
    const auto result = q.fixed.empty() ? reader.lookupTransform(q.target, q.source, source) :
      reader.lookupTransform(q.target, q.target_time.time_since_epoch().count(),
        q.source, source, q.fixed);
    if (result || q.timeout == 0ns || !detail::can_wait(result.status)) {
      if (result.status == tf2_shm::Status::listener_unavailable) {
        reply(Status::LISTENER_UNAVAILABLE, "Listener unavailable", nullptr);
      } else {
        const auto message = detail::to_transform(result, q.target, q.source);
        reply(Status::OK, "", &message);
      }
      return;
    }
    const auto elapsed = std::chrono::steady_clock::now() - start;
    if (elapsed >= q.timeout) {
      reply(Status::TIMEOUT, "Transform wait timed out", nullptr);
      return;
    }
    const auto remaining = q.timeout - elapsed;
    if (pending_.size() >= limit_) {
      reply(Status::BUSY, "Too many pending transform requests", nullptr);
      return;
    }

    // Register before waiting. A sample can arrive between the initial probe
    // and waitForTransform(), in which case the callback runs inline.
    const auto id = ++next_;
    pending_.emplace(id, Pending{reply, {}});
    auto complete = [weak = weak_from_this(), id](const Future & future) {
        if (auto self = weak.lock()) {self->complete(id, future);}
      };
    try {
      auto future = q.fixed.empty() ?
        buffer_.waitForTransform(q.target, q.source, q.source_time, remaining, complete) :
        buffer_.waitForTransform(q.target, q.target_time, q.source, q.source_time, q.fixed,
          remaining, complete);
      auto it = pending_.find(id);
      if (it != pending_.end()) {it->second.future.emplace(std::move(future));}
    } catch (...) {
      if (pending_.erase(id)) {throw;}
    }
  }

private:
  void complete(uint64_t id, const Future & future)
  {
    check_clock();
    auto entry = pending_.extract(id);
    if (!entry) {return;}
    auto & reply = entry.mapped().reply;
    try {
      reply(Status::OK, "", &future.get());
    } catch (const std::exception & e) {
      reply(code(e), e.what(), nullptr);
    }
  }

  void check_clock()
  {
    if (reset_.exchange(false)) {cancel_all(Status::CLOCK_RESET, "ROS clock reset");}
  }

  void cancel_all(uint8_t status, const char * reason)
  {
    for (auto & [id, request] : pending_) {
      (void)id;
      if (request.future) {buffer_.cancel(*request.future);}
      request.reply(status, reason, nullptr);
    }
    pending_.clear();
  }

  Buffer buffer_;
  const size_t limit_;
  const tf2::Duration max_timeout_;
  uint64_t next_{};
  std::map<uint64_t, Pending> pending_;
  std::atomic<bool> reset_{false};
  rclcpp::TimerBase::SharedPtr dispatch_;
};
}  // namespace

class LookupProvider final : public rclcpp::Node
{
public:
  explicit LookupProvider(const rclcpp::NodeOptions & options)
  : Node("tf2_shm_lookup_provider", options)
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    BufferOptions config;
    config.shm_namespace = declare_parameter("common.shm_namespace", config.shm_namespace, startup);
    config.shm_prefix = declare_parameter("common.shm_prefix", config.shm_prefix, startup);
    const auto limit = declare_parameter<int>("requests.max_pending", 128, startup);
    const auto seconds = declare_parameter("requests.max_timeout_seconds", 5.0, startup);
    if (limit < 1 || limit > 128 || !std::isfinite(seconds) || seconds < 0 || seconds > 1e9) {
      throw std::invalid_argument("Expected max_pending in [1,128] and max_timeout_seconds in [0,1e9]");
    }
    requests_ = std::make_shared<Requests>(*this, config, limit, tf2::durationFromSec(seconds));
    jump_ = requests_->watch_clock(*this);
    serve<srv::LookupTransform>("~/lookup_transform");
    serve<srv::LookupTransformFull>("~/lookup_transform_full");
    serve<srv::CanTransform>("~/can_transform");
    serve<srv::CanTransformFull>("~/can_transform_full");
  }

private:
  template<class Service>
  void serve(const std::string & name)
  {
    // The deferred signature leaves ownership of the response with us.
    const std::weak_ptr<Requests> weak = requests_;
    auto callback = [weak, logger = get_logger()](
      std::shared_ptr<rclcpp::Service<Service>> service,
      std::shared_ptr<rmw_request_id_t> header,
      std::shared_ptr<typename Service::Request> request) {
        Reply reply = [service, header, logger](uint8_t status, const std::string & message,
          const Transform * transform) {
            typename Service::Response response;
            response.status.code = status;
            response.status.message = message;
            if constexpr (std::is_same_v<Service, srv::CanTransform> ||
              std::is_same_v<Service, srv::CanTransformFull>)
            {
              response.can_transform = status == Status::OK;
            } else if (transform) {
              response.transform = *transform;
            }
            try {
              service->send_response(*header, response);
            } catch (const std::exception & e) {
              RCLCPP_WARN(logger, "Unable to deliver TF response: %s", e.what());
            }
          };
        if (auto state = weak.lock()) {
          try {
            state->submit(Query(*request), reply);
          } catch (const std::exception & e) {
            reply(code(e), e.what(), nullptr);
          }
        } else {
          reply(Status::SHUTTING_DOWN, "Lookup provider shutting down", nullptr);
        }
      };
    services_.push_back(create_service<Service>(name, callback));
  }

  std::vector<rclcpp::ServiceBase::SharedPtr> services_;
  std::shared_ptr<Requests> requests_;
  // Unregister before releasing the last Requests reference, outside the clock callback.
  rclcpp::JumpHandler::SharedPtr jump_;
};
}  // namespace tf2_shm_ros

RCLCPP_COMPONENTS_REGISTER_NODE(tf2_shm_ros::LookupProvider)
