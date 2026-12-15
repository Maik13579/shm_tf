// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Adapted for the TF2 buffer interfaces.

#include "tf2_shm_client/buffer_client.hpp"

#include <tf2_shm_interfaces/msg/buffer_status.hpp>
#include <tf2_shm_interfaces/srv/can_transform.hpp>
#include <tf2_shm_interfaces/srv/can_transform_full.hpp>
#include <tf2_shm_interfaces/srv/lookup_transform.hpp>
#include <tf2_shm_interfaces/srv/lookup_transform_full.hpp>

#include <algorithm>
#include <limits>
#include <map>
#include <mutex>

namespace tf2_shm_client
{
namespace
{
using namespace std::chrono_literals;
namespace srv = tf2_shm_interfaces::srv;
using Status = tf2_shm_interfaces::msg::BufferStatus;
using Transform = geometry_msgs::msg::TransformStamped;
using Future = tf2_ros::TransformStampedFuture;
using Callback = tf2_ros::TransformReadyCallback;
using tf2::Duration;
using tf2::TimePoint;

void check(const Status & status)
{
  switch (status.code) {
    case Status::OK: return;
    case Status::INVALID_ARGUMENT: throw tf2::InvalidArgumentException(status.message);
    case Status::TIMEOUT: throw tf2::TimeoutException(status.message);
    case Status::CONNECTIVITY_ERROR: throw tf2::ConnectivityException(status.message);
    case Status::EXTRAPOLATION_ERROR: throw tf2::ExtrapolationException(status.message);
    case Status::LOOKUP_ERROR:
    case Status::LISTENER_UNAVAILABLE: throw tf2::LookupException(status.message);
    default: throw tf2::TransformException(status.message);
  }
}

template<class T>
T encode(Duration duration)
{
  const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(duration);
  if (duration < 0ns || seconds.count() > std::numeric_limits<int32_t>::max()) {
    throw tf2::InvalidArgumentException("Expected a nonnegative time within ROS message range");
  }
  T result;
  result.sec = static_cast<int32_t>(seconds.count());
  result.nanosec = static_cast<uint32_t>((duration - seconds).count());
  return result;
}

template<class Service>
auto request(const std::string & target, const std::string & source, TimePoint time,
  Duration timeout)
{
  auto req = std::make_shared<typename Service::Request>();
  req->target_frame = target;
  req->source_frame = source;
  req->time = encode<builtin_interfaces::msg::Time>(time.time_since_epoch());
  req->timeout = encode<builtin_interfaces::msg::Duration>(timeout);
  return req;
}

template<class Service>
auto request(const std::string & target, TimePoint target_time, const std::string & source,
  TimePoint source_time, const std::string & fixed, Duration timeout)
{
  auto req = std::make_shared<typename Service::Request>();
  req->target_frame = target;
  req->source_frame = source;
  req->fixed_frame = fixed;
  req->source_time = encode<builtin_interfaces::msg::Time>(source_time.time_since_epoch());
  req->target_time = encode<builtin_interfaces::msg::Time>(target_time.time_since_epoch());
  req->timeout = encode<builtin_interfaces::msg::Duration>(timeout);
  return req;
}

struct Pending
{
  std::promise<Transform> promise;
  Future future{promise.get_future().share()};
  Callback callback;
  rclcpp::TimerBase::SharedPtr timer;
  std::function<void()> remove;
};

template<class Service>
auto call(const std::shared_ptr<rclcpp::Client<Service>> & client,
  typename Service::Request::SharedPtr req, Duration budget)
{
  if (!client->service_is_ready()) {throw tf2::LookupException("Lookup provider unavailable");}
  auto future = client->async_send_request(req);
  if (future.wait_for(budget) != std::future_status::ready) {
    client->remove_pending_request(future.request_id);
    throw tf2::TimeoutException("Lookup provider response timed out");
  }
  auto response = future.get();
  check(response->status);
  return response;
}

template<class Fn>
bool available(Fn fn, std::string * error)
{
  try {
    auto response = fn();
    if (error) {error->clear();}
    return response->can_transform;
  } catch (const tf2::TransformException & e) {
    if (error) {*error = e.what();}
    return false;
  }
}
}  // namespace

struct BufferClient::Impl : std::enable_shared_from_this<Impl>
{
  Interfaces node;
  ClientOptions options;
  rclcpp::Client<srv::LookupTransform>::SharedPtr lookup;
  rclcpp::Client<srv::LookupTransformFull>::SharedPtr full;
  rclcpp::Client<srv::CanTransform>::SharedPtr can;
  rclcpp::Client<srv::CanTransformFull>::SharedPtr can_full;
  std::mutex mutex;
  std::map<uint64_t, std::shared_ptr<Pending>> pending;

  template<class Service>
  auto make(const std::string & name)
  {
#ifdef TF2_SHM_LEGACY_CLIENT_QOS
    const auto qos = rclcpp::ServicesQoS().get_rmw_qos_profile();
#else
    const auto qos = rclcpp::ServicesQoS();
#endif
    return rclcpp::create_client<Service>(node.base, node.graph, node.services,
      name, qos, options.callback_group);
  }

  Duration budget(Duration timeout) const
  {
    if (timeout < 0ns || timeout >= Duration::max() - options.response_margin) {
      throw tf2::InvalidArgumentException("Invalid timeout");
    }
    return timeout + options.response_margin;
  }

  // Whichever of response, timer and cancellation removes the entry first
  // owns completion. Neither middleware cleanup nor user code holds the lock.
  void finish(uint64_t id, const Transform * value, std::exception_ptr error, bool cancel = false)
  {
    std::shared_ptr<Pending> item;
    {
      std::lock_guard lock(mutex);
      auto entry = pending.extract(id);
      if (!entry) {return;}
      item = std::move(entry.mapped());
    }
    if (item->timer) {item->timer->cancel();}
    if (item->remove) {item->remove();}
    if (error) {item->promise.set_exception(error);}
    else {item->promise.set_value(*value);}
    if (!cancel && item->callback) {
      try {
        item->callback(item->future);
      } catch (...) {
        RCLCPP_ERROR(rclcpp::get_logger("tf2_shm_client"), "Transform callback threw");
      }
    }
  }

  void cancel(uint64_t id)
  {
    finish(id, nullptr, std::make_exception_ptr(tf2::LookupException("Request cancelled")), true);
  }

  template<class Service>
  Future send(const std::shared_ptr<rclcpp::Client<Service>> & client,
    typename Service::Request::SharedPtr req, Duration timeout, Callback callback)
  {
    const auto limit = budget(timeout);
    if (!client->service_is_ready()) {throw tf2::LookupException("Lookup provider unavailable");}
    auto item = std::make_shared<Pending>();
    item->callback = std::move(callback);
    const auto weak = weak_from_this();
    const auto id = next_id.fetch_add(1);
    item->future.setHandle(id);
    std::unique_lock lock(mutex);
    pending.emplace(id, item);
    try {
      auto raw = client->async_send_request(req,
          [weak, id](typename rclcpp::Client<Service>::SharedFuture response) {
            if (auto owner = weak.lock()) {
              try {
                auto result = response.get();
                check(result->status);
                owner->finish(id, &result->transform, {});
              } catch (...) {
                owner->finish(id, nullptr, std::current_exception());
              }
            }
          });
      item->remove = [client, key = raw.request_id] {client->remove_pending_request(key);};
      item->timer = rclcpp::create_wall_timer(limit, [weak, id] {
          if (auto owner = weak.lock()) {
            owner->finish(id, nullptr, std::make_exception_ptr(
                tf2::TimeoutException("Lookup provider response timed out")));
          }
        }, options.callback_group, node.base.get(), node.timers.get());
    } catch (...) {
      lock.unlock();
      cancel(id);
      throw;
    }
    return item->future;
  }

  inline static std::atomic<uint64_t> next_id{1};
};

BufferClient::BufferClient(Interfaces interfaces, std::string provider, ClientOptions options)
: impl_(std::make_shared<Impl>())
{
  while (!provider.empty() && provider.back() == '/') {provider.pop_back();}
  if (provider.empty() || options.response_margin <= 0ns) {
    throw std::invalid_argument("Provide a nonempty provider and a positive response margin");
  }
  if (!options.callback_group) {options.callback_group = interfaces.base->get_default_callback_group();}
  impl_->node = std::move(interfaces);
  impl_->options = options;
  impl_->lookup = impl_->make<srv::LookupTransform>(provider + "/lookup_transform");
  impl_->full = impl_->make<srv::LookupTransformFull>(provider + "/lookup_transform_full");
  impl_->can = impl_->make<srv::CanTransform>(provider + "/can_transform");
  impl_->can_full = impl_->make<srv::CanTransformFull>(provider + "/can_transform_full");
}

BufferClient::~BufferClient()
{
  std::unique_lock lock(impl_->mutex);
  while (!impl_->pending.empty()) {
    const auto id = impl_->pending.begin()->first;
    lock.unlock();
    impl_->cancel(id);
    lock.lock();
  }
}

bool BufferClient::waitForServer(Duration timeout) const
{
  if (timeout < 0ns) {throw std::invalid_argument("Negative discovery timeout");}
  const auto start = std::chrono::steady_clock::now();
  auto wait = [&](const auto & client) {
      auto elapsed = std::chrono::duration_cast<Duration>(std::chrono::steady_clock::now() - start);
      return client->wait_for_service(std::max(0ns, timeout - elapsed));
    };
  return wait(impl_->lookup) && wait(impl_->full) && wait(impl_->can) && wait(impl_->can_full);
}

Transform BufferClient::lookupTransform(const std::string & target, const std::string & source,
  const TimePoint & time, Duration timeout) const
{
  return call(impl_->lookup, request<srv::LookupTransform>(target, source, time, timeout),
    impl_->budget(timeout))->transform;
}

Transform BufferClient::lookupTransform(const std::string & target, const TimePoint & target_time,
  const std::string & source, const TimePoint & source_time, const std::string & fixed,
  Duration timeout) const
{
  return call(impl_->full, request<srv::LookupTransformFull>(
      target, target_time, source, source_time, fixed, timeout), impl_->budget(timeout))->transform;
}

bool BufferClient::canTransform(const std::string & target, const std::string & source,
  const TimePoint & time, Duration timeout, std::string * error) const
{
  return available([&] {
      return call(impl_->can, request<srv::CanTransform>(target, source, time, timeout),
        impl_->budget(timeout));
    }, error);
}

bool BufferClient::canTransform(const std::string & target, const TimePoint & target_time,
  const std::string & source, const TimePoint & source_time, const std::string & fixed,
  Duration timeout, std::string * error) const
{
  return available([&] {
      return call(impl_->can_full, request<srv::CanTransformFull>(
          target, target_time, source, source_time, fixed, timeout), impl_->budget(timeout));
    }, error);
}

Future BufferClient::waitForTransform(const std::string & target, const std::string & source,
  const TimePoint & time, const Duration & timeout, Callback callback)
{
  return impl_->send(impl_->lookup, request<srv::LookupTransform>(target, source, time, timeout),
    timeout, std::move(callback));
}

Future BufferClient::waitForTransform(const std::string & target, const TimePoint & target_time,
  const std::string & source, const TimePoint & source_time, const std::string & fixed,
  const Duration & timeout, Callback callback)
{
  return impl_->send(impl_->full, request<srv::LookupTransformFull>(
      target, target_time, source, source_time, fixed, timeout), timeout, std::move(callback));
}

void BufferClient::cancel(const Future & future)
{
  impl_->cancel(future.getHandle());
}
}  // namespace tf2_shm_client
