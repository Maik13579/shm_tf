// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Complete TF2 futures from event-driven native waits.

#include "buffer_internal.hpp"

#include <algorithm>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <optional>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <utility>

#include <rclcpp/contexts/default_context.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_msgs/srv/frame_graph.hpp>
#include <tf2_ros/create_timer_ros.hpp>

#include "tf2_shm_core/async_waiter.hpp"
#include "tf2_shm_core/detail/trace.hpp"

namespace tf2_shm_ros
{
namespace
{
using namespace std::chrono_literals;
using Handle = tf2::TransformableRequestHandle;
using Future = tf2_ros::TransformStampedFuture;
using Callback = tf2_ros::TransformReadyCallback;
using Message = geometry_msgs::msg::TransformStamped;
using Timer = tf2_ros::CreateTimerInterface;
using tf2_shm::Result;
using tf2_shm::Status;

constexpr std::size_t max_pending = 128;

// A callback may destroy its own buffer, including from nested delivery.
class AsyncScope
{
public:
  explicit AsyncScope(const void * owner) : owner_(owner), previous_(current_)
  {current_ = this;}

  ~AsyncScope() {current_ = previous_;}

  static bool contains(const void * owner)
  {
    for (auto scope = current_; scope; scope = scope->previous_) {
      if (scope->owner_ == owner) {return true;}
    }
    return false;
  }

private:
  static thread_local const AsyncScope * current_;
  const void * owner_;
  const AsyncScope * previous_;
};

thread_local const AsyncScope * AsyncScope::current_ = nullptr;

// Rolling bundles the same two node interfaces into a single constructor argument.
template<typename TimerType = tf2_ros::CreateTimerROS>
Timer::SharedPtr make_ros_timer(rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
  rclcpp::node_interfaces::NodeTimersInterface::SharedPtr timers,
  rclcpp::CallbackGroup::SharedPtr group = {})
{
  if constexpr (std::is_constructible_v<TimerType, decltype(base), decltype(timers),
    decltype(group)>)
  {
    return std::make_shared<TimerType>(std::move(base), std::move(timers), std::move(group));
  } else {
    return std::make_shared<TimerType>(
      typename TimerType::RequiredInterfaces{std::move(base), std::move(timers)}, std::move(group));
  }
}

// Prefer the rclcpp QoS overload when available. Humble takes the RMW profile.
template<typename Node, typename ServiceCallback>
auto create_frame_service(Node & node, ServiceCallback && callback, const rclcpp::QoS & qos, int)
-> decltype(node.template create_service<tf2_msgs::srv::FrameGraph>(
    "tf2_frames", std::forward<ServiceCallback>(callback), qos))
{
  return node.template create_service<tf2_msgs::srv::FrameGraph>(
    "tf2_frames", std::forward<ServiceCallback>(callback), qos);
}

template<typename Node, typename ServiceCallback>
auto create_frame_service(Node & node, ServiceCallback && callback, const rclcpp::QoS & qos, long)
{
  return node.template create_service<tf2_msgs::srv::FrameGraph>(
    "tf2_frames", std::forward<ServiceCallback>(callback), qos.get_rmw_qos_profile());
}

bool can_wait(Status status)
{
  return status == Status::empty || status == Status::future || status == Status::unknown_frame ||
         status == Status::disconnected || status == Status::busy ||
         status == Status::listener_unavailable;
}

void remove_timer(const Timer::SharedPtr & timer, tf2_ros::TimerHandle handle) noexcept
{
  try {
    timer->remove(handle);
  } catch (const std::exception &) {
    // Cancellation and an already enqueued timer may remove the same handle.
  }
}

struct Request
{
  std::promise<Message> promise;
  Future future{promise.get_future().share()};
  Callback callback;
  std::optional<tf2_shm::Cancellation> cancellation;
  std::string target, source, fixed;
  tf2_shm::Timestamp target_stamp{};
  tf2_shm::Timestamp stamp{};
  tf2_shm::Deadline deadline;
  std::atomic<bool> resolved{false};
  Timer::SharedPtr executor;
  Timer::SharedPtr timer;
  std::optional<tf2_ros::TimerHandle> timer_handle;

  void resolve(const Result & result)
  {
    if (resolved.exchange(true)) {return;}
    try {
      promise.set_value(detail::to_transform(result, target, source));
    } catch (...) {
      promise.set_exception(std::current_exception());
    }
  }

  void fail(std::exception_ptr failure)
  {
    if (!resolved.exchange(true)) {promise.set_exception(std::move(failure));}
  }

  void cancel()
  {
    if (cancellation) {cancellation->cancel();}
    fail(std::make_exception_ptr(tf2::LookupException("TF wait cancelled")));
  }
};
}  // namespace

struct Buffer::AsyncState : std::enable_shared_from_this<AsyncState>
{
  std::mutex mutex;
  std::condition_variable done;
  std::unordered_map<Handle, std::shared_ptr<Request>> pending;
  Timer::SharedPtr executor_timer;
  std::shared_ptr<tf2_shm::AsyncWaiter> waiter;
  std::size_t workers{};
  std::size_t dispatches{};
  bool closing{};

  // The pending check and dispatch count update share the same lock as stop().
  // Keep the count until the timer is published or cleaned up, or the callback returns.
  struct ActiveDispatch
  {
    AsyncState & state;
    const AsyncScope scope{&state};

    ~ActiveDispatch()
    {
      {
        std::lock_guard lock(state.mutex);
        --state.dispatches;
      }
      state.done.notify_all();
    }
  };

  void deliver(Handle handle)
  {
    std::shared_ptr<Request> request;
    {
      std::lock_guard lock(mutex);
      const auto found = pending.find(handle);
      if (found == pending.end()) {return;}
      request = std::move(found->second);
      pending.erase(found);
      if (!request->callback) {return;}
      ++dispatches;
    }
    const ActiveDispatch dispatch{*this};
    TF2_SHM_TRACE(async_callback_begin, handle);
    try {
      request->callback(request->future);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(rclcpp::get_logger("tf2_shm_ros"), "TF callback failed: %s", error.what());
    } catch (...) {
      RCLCPP_ERROR(rclcpp::get_logger("tf2_shm_ros"), "TF callback threw an unknown exception");
    }
    TF2_SHM_TRACE(async_callback_end, handle);
  }

  void schedule(Handle handle)
  {
    Timer::SharedPtr timer;
    {
      std::lock_guard lock(mutex);
      auto found = pending.find(handle);
      if (found == pending.end()) {return;}
      // Futures without a callback need no executor dispatch.
      timer = found->second->callback ? found->second->executor : nullptr;
      if (timer) {++dispatches;}
      TF2_SHM_TRACE(async_ready, handle);
    }
    if (!timer) {
      deliver(handle);
      return;
    }
    const ActiveDispatch dispatch{*this};
    const auto weak_state = weak_from_this();
    const std::weak_ptr<Timer> weak_timer = timer;
    tf2_ros::TimerHandle timer_handle;
    try {
      // The timer is a one-shot executor handoff. Transform availability is
      // detected in the native futex wait, before creating this timer.
      timer_handle = timer->createTimer(std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME), 1ns,
          [weak_state, weak_timer, handle](tf2_ros::TimerHandle id) {
            if (const auto owner = weak_timer.lock()) {remove_timer(owner, id);}
            if (const auto state = weak_state.lock()) {state->deliver(handle);}
          });
    } catch (const std::exception & error) {
      RCLCPP_DEBUG(rclcpp::get_logger("tf2_shm_ros"), "TF callback executor stopped: %s", error.what());
      cancel(handle);
      return;
    }
    {
      std::lock_guard lock(mutex);
      const auto found = pending.find(handle);
      if (found != pending.end()) {
        found->second->timer = timer;
        found->second->timer_handle = timer_handle;
        return;
      }
    }
    remove_timer(timer, timer_handle);
  }

  void cancel(Handle handle)
  {
    std::shared_ptr<Request> request;
    {
      std::lock_guard lock(mutex);
      const auto found = pending.find(handle);
      if (found == pending.end()) {return;}
      request = std::move(found->second);
      pending.erase(found);
      if (waiter) {waiter->erase(handle);}
    }
    TF2_SHM_TRACE(async_cancelled, handle);
    request->cancel();
    if (request->timer_handle) {remove_timer(request->timer, *request->timer_handle);}
  }

  void start_dedicated(const std::shared_ptr<Request> & request,
    const std::shared_ptr<tf2_shm::Buffer> & native)
  {
    const auto handle = request->future.getHandle();
    try {
      std::lock_guard lock(mutex);
      if (!pending.count(handle)) {return;}
      request->cancellation.emplace();
      ++workers;
      try {
        std::thread([state = shared_from_this(), native, request, handle] {
            const AsyncScope scope(state.get());
            try {
              const auto remaining = std::chrono::duration_cast<tf2::Duration>(
                request->deadline - std::chrono::steady_clock::now());
              const auto timeout = std::max(remaining, 0ns);
              auto result = request->fixed.empty() ?
                native->lookupTransform(request->target, request->source, request->stamp,
                  timeout, &*request->cancellation) :
                native->lookupTransform(request->target, request->target_stamp, request->source,
                  request->stamp, request->fixed, timeout, &*request->cancellation);
              if (remaining <= 0ns && can_wait(result.status)) {result.status = Status::timeout;}
              request->resolve(result);
            } catch (...) {
              request->fail(std::current_exception());
            }
            state->schedule(handle);
            {
              std::lock_guard lock(state->mutex);
              --state->workers;
            }
            state->done.notify_all();
          }).detach();
      } catch (...) {
        --workers;
        done.notify_all();
        throw;
      }
    } catch (...) {
      request->fail(std::current_exception());
      schedule(handle);
    }
  }

  void wake_waiter()
  {
    std::lock_guard lock(mutex);
    if (waiter) {waiter->interrupt();}
  }

  void stop(tf2_shm::Buffer & native)
  {
    std::unordered_map<Handle, std::shared_ptr<Request>> cancelled;
    {
      std::lock_guard lock(mutex);
      closing = true;
      cancelled.swap(pending);
      if (waiter) {
        for (const auto & [handle, request] : cancelled) {
          (void)request;
          waiter->erase(handle);
        }
      }
    }
    for (const auto & [handle, request] : cancelled) {
      (void)handle;
      TF2_SHM_TRACE(async_cancelled, handle);
      request->cancel();
    }
    // Close native waits after settling pending futures. Closing also lets a
    // callback already in progress finish a blocking lookup before we drain it.
    native.close();
    for (const auto & [handle, request] : cancelled) {
      (void)handle;
      if (request->timer_handle) {remove_timer(request->timer, *request->timer_handle);}
    }
    if (!AsyncScope::contains(this)) {
      std::unique_lock lock(mutex);
      done.wait(lock, [&] {return workers == 0 && dispatches == 0;});
    }
  }
};

Buffer::Buffer(BufferOptions options)
: Buffer(std::move(options), rclcpp::contexts::get_global_default_context())
{
  auto context = rclcpp::contexts::get_global_default_context();
  if (context->is_valid()) {bind_shutdown(std::move(context));}
}

Buffer::Buffer(BufferOptions options, rclcpp::Context::SharedPtr context)
: native_(std::make_shared<tf2_shm::Buffer>([&] {
    if (!options.domain_id && context->is_valid()) {options.domain_id = context->get_domain_id();}
    return std::move(options);
  }())), async_(std::make_shared<AsyncState>())
{}

void Buffer::bind_shutdown(rclcpp::Context::SharedPtr context)
{
  const std::weak_ptr<tf2_shm::Buffer> reader = native_;
  const std::weak_ptr<AsyncState> async = async_;
  shutdown_handle_ = context->add_on_shutdown_callback([reader, async] {
      if (const auto buffer = reader.lock()) {buffer->close();}
      if (const auto state = async.lock()) {state->wake_waiter();}
    });
  context_ = context;
  if (!context->is_valid()) {native_->close();}
}

Buffer::Buffer(rclcpp::Node & node, BufferOptions options)
: Buffer(node.get_node_base_interface(), node.get_node_timers_interface(), std::move(options), {})
{}

Buffer::Buffer(rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
  rclcpp::node_interfaces::NodeTimersInterface::SharedPtr timers, BufferOptions options,
  rclcpp::CallbackGroup::SharedPtr group)
: Buffer(std::move(options), base->get_context())
{
  setCreateTimerInterface(make_ros_timer(base, std::move(timers), std::move(group)));
  bind_shutdown(base->get_context());
}

Buffer::Buffer(rclcpp::Clock::SharedPtr clock, tf2::Duration, rclcpp::Node::SharedPtr node,
  const rclcpp::QoS & qos)
: Buffer(BufferOptions{}, node ? node->get_node_base_interface()->get_context() :
    rclcpp::contexts::get_global_default_context())
{
  if (!clock) {throw std::invalid_argument("TF2 buffer requires a valid clock");}
  if (!node) {
    auto context = rclcpp::contexts::get_global_default_context();
    if (context->is_valid()) {bind_shutdown(std::move(context));}
    return;
  }
  setCreateTimerInterface(make_ros_timer(
      node->get_node_base_interface(), node->get_node_timers_interface()));
  std::weak_ptr<const tf2_shm::Buffer> reader = native_;
  frames_service_ = create_frame_service(*node,
      [reader](const tf2_msgs::srv::FrameGraph::Request::SharedPtr,
        tf2_msgs::srv::FrameGraph::Response::SharedPtr response) {
        const auto buffer = reader.lock();
        response->frame_yaml = buffer ? detail::frame_yaml(*buffer, tf2::TimePointZero) : "{}";
      }, qos, 0);
  bind_shutdown(node->get_node_base_interface()->get_context());
}

Buffer::~Buffer()
{
  async_->stop(*native_);
  if (const auto context = context_.lock()) {context->remove_on_shutdown_callback(shutdown_handle_);}
  frames_service_.reset();
}

void Buffer::setCreateTimerInterface(Timer::SharedPtr timer)
{
  std::lock_guard lock(async_->mutex);
  async_->executor_timer = std::move(timer);
}

Future Buffer::waitForTransform(const std::string & target, const std::string & source,
  const rclcpp::Time & time, const rclcpp::Duration & timeout, Callback callback)
{
  return waitForTransform(target, source, tf2_ros::fromRclcpp(time),
    tf2_ros::fromRclcpp(timeout), std::move(callback));
}

Future Buffer::waitForTransform(const std::string & target, const std::string & source,
  const tf2::TimePoint & time, const tf2::Duration & timeout, Callback callback)
{
  return wait(target, source, time, timeout, std::move(callback), nullptr, time);
}

Future Buffer::waitForTransform(const std::string & target, const rclcpp::Time & target_time,
  const std::string & source, const rclcpp::Time & source_time, const std::string & fixed,
  const rclcpp::Duration & timeout, Callback callback)
{
  return waitForTransform(target, tf2_ros::fromRclcpp(target_time), source,
    tf2_ros::fromRclcpp(source_time), fixed, tf2_ros::fromRclcpp(timeout), std::move(callback));
}

Future Buffer::waitForTransform(const std::string & target, const tf2::TimePoint & target_time,
  const std::string & source, const tf2::TimePoint & source_time, const std::string & fixed,
  const tf2::Duration & timeout, Callback callback)
{
  return wait(target, source, source_time, timeout, std::move(callback), &fixed, target_time);
}

Future Buffer::wait(const std::string & target, const std::string & source,
  const tf2::TimePoint & time, const tf2::Duration & timeout, Callback callback,
  const std::string * fixed, const tf2::TimePoint & target_time)
{
  const auto started = std::chrono::steady_clock::now();
  const auto stamp = time.time_since_epoch().count();
  const auto target_stamp = target_time.time_since_epoch().count();
  Result result{Status::invalid_argument};
  if (detail::valid_name(target) && detail::valid_name(source) &&
    (!fixed || detail::valid_name(*fixed)))
  {
    result = fixed ? native_->lookupTransform(target, target_stamp, source, stamp, *fixed) :
      native_->lookupTransform(target, source, stamp);
  }
  if (!can_wait(result.status) || timeout <= tf2::Duration::zero()) {
    std::promise<Message> immediate;
    Future future(immediate.get_future().share());
    if (can_wait(result.status)) {result.status = Status::timeout;}
    try {
      immediate.set_value(detail::to_transform(result, target, source));
    } catch (...) {
      future.setHandle(std::numeric_limits<Handle>::max());
      immediate.set_exception(std::current_exception());
    }
    if (callback) {callback(future);}
    return future;
  }

  const auto request = std::make_shared<Request>();
  request->callback = std::move(callback);
  const auto handle = tf2_shm::AsyncWaiter::nextId();
  request->future.setHandle(handle);
  const auto state = async_;
  request->target = target;
  request->source = source;
  request->stamp = stamp;
  request->target_stamp = target_stamp;
  if (fixed) {request->fixed = *fixed;}
  request->deadline = timeout >= tf2_shm::Deadline::max() - started ?
    tf2_shm::Deadline::max() : started + timeout;
  const auto native = native_;
  {
    std::lock_guard lock(state->mutex);
    if (state->closing || state->workers >= max_pending || state->pending.size() >= max_pending) {
      throw tf2::LookupException("tf2_shm cannot accept another pending transform request");
    }
    request->executor = state->executor_timer;
    state->pending.emplace(handle, request);
    TF2_SHM_TRACE(async_request, handle, stamp, target.c_str(), source.c_str());
    try {
      // A direct application callback may block or wait on another future. Keep it
      // on its own thread so it cannot stall lookups for the shared backend.
      if (request->executor || !request->callback) {
        if (!state->waiter) {state->waiter = native->asyncWaiter();}
        if (state->waiter && state->waiter->add(handle, request->deadline,
            [native, request] {
              if (request->fixed.empty()) {
                return native->observeLookup(request->target, request->source, request->stamp);
              }
              return native->observeLookup(request->target, request->target_stamp,
                request->source, request->stamp, request->fixed);
            },
            [state, request, native, handle](std::optional<Result> ready) {
              if (ready) {
                request->resolve(*ready);
                state->schedule(handle);
              } else {
                state->start_dedicated(request, native);
              }
            }))
        {
          return request->future;
        }
      }
    } catch (...) {
      state->pending.erase(handle);
      throw;
    }
  }
  state->start_dedicated(request, native);
  return request->future;
}

void Buffer::cancel(const Future & future) {async_->cancel(future.getHandle());}
Handle Buffer::addTransformableRequest(const TransformableCallback & callback,
  const std::string & target, const std::string & source, tf2::TimePoint time)
{
  return waitForTransform(target, source, time, tf2::Duration::max(),
      [callback, target, source, time](const Future & future) {
        const auto id = future.getHandle();
        if (!callback || id == 0 || id == std::numeric_limits<Handle>::max()) {return;}
        auto result = tf2::TransformAvailable;
        try {
          future.get();
        } catch (const tf2::TransformException &) {
          result = tf2::TransformFailure;
        }
        callback(id, target, source, time, result);
      }).getHandle();
}

void Buffer::cancelTransformableRequest(Handle handle) {async_->cancel(handle);}
}  // namespace tf2_shm_ros
