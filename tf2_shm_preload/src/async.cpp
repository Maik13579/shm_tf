// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Interpose stock TF2 futures without storing callbacks that use stock Buffer internals.

#include "preload_internal.hpp"

#include <tf2_ros/buffer.hpp>
#include <tf2/exceptions.hpp>
#include <sys/eventfd.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <optional>
#include <system_error>
#include <thread>
#include <unordered_map>
#include <vector>

namespace
{
using Handle = tf2::TransformableRequestHandle;
using Future = tf2_ros::TransformStampedFuture;
using Callback = tf2_ros::TransformReadyCallback;
using Timer = tf2_ros::CreateTimerInterface;
using TimerId = tf2_ros::TimerHandle;
using Message = geometry_msgs::msg::TransformStamped;
using Observation = tf2_shm::Buffer::LookupObservation;
constexpr auto no_request = std::numeric_limits<Handle>::max();
// One ring per request, plus shared discovery/registry and local notification.
// Bound submissions below the kernel's 128-slot vector limit.
constexpr std::size_t max_requests = 120;

struct Owner
{
  bool closing{};
  std::size_t callbacks{};
};

// A callback can destroy its own buffer. Wait for other callbacks during
// teardown without waiting for the current thread to return from itself.
struct CallbackScope
{
  static thread_local const CallbackScope * current;
  const Owner * owner;
  const CallbackScope * prior = current;
  explicit CallbackScope(const Owner * value) : owner(value) {current = this;}
  ~CallbackScope() {current = prior;}
  static std::size_t count(const Owner * owner)
  {
    std::size_t active = 0;
    for (auto * scope = current; scope; scope = scope->prior) {
      active += !owner || scope->owner == owner;
    }
    return active;
  }
};
thread_local const CallbackScope * CallbackScope::current = nullptr;

struct Request
{
  std::shared_ptr<Owner> owner;
  std::promise<Message> promise;
  Future future{promise.get_future().share()};
  std::string target, source;
  tf2::TimePoint time;
  Callback callback;
  Timer::SharedPtr timer;
  std::optional<TimerId> timer_id;
  std::optional<TimerId> delivery_id;
};

void disarm(const Request & request) noexcept
{
  for (const auto id : {request.timer_id, request.delivery_id}) {
    if (!id) {continue;}
    try {request.timer->remove(*id);} catch (...) {
      // The timer may already have been removed during executor shutdown.
    }
  }
}

class Scheduler : public std::enable_shared_from_this<Scheduler>
{
public:
  Scheduler()
  : reader_(tf2_shm_preload::reader()), discovery_(tf2_shm::namespace_base(
      tf2_shm_preload::options()) + "_discovery"), event_(eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK))
  {
    if (event_ < 0) {throw std::system_error(errno, std::generic_category(), "preload eventfd");}
  }
  ~Scheduler() {close(event_);}

  Future enqueue(const std::shared_ptr<Request> & request, rclcpp::Clock::SharedPtr clock,
    tf2::Duration timeout)
  {
    std::lock_guard lock(mutex_);
    if (stopping_ || request->owner->closing || requests_.size() >= max_requests || failed_) {
      throw tf2::LookupException("TF2 preload async worker unavailable or queue full");
    }
    if (!worker_.joinable()) {worker_ = std::thread(&Scheduler::run, this);}
    const auto id = next_++;
    request->future.setHandle(id);
    requests_.emplace(id, request);
    try {
      // Preserve the clock configured on the stock Buffer. The native worker
      // only watches data, so pausing simulation also pauses this timeout.
      const auto weak = weak_from_this();
      request->timer_id = request->timer->createTimer(std::move(clock), timeout,
          [weak, id](TimerId) {
            if (auto state = weak.lock()) {state->finish(id, Completion::timeout);}
          });
    } catch (...) {
      requests_.erase(id);
      throw;
    }
    wake();
    return request->future;
  }

  void cancel(const std::shared_ptr<Owner> & owner, Handle id)
  {
    std::shared_ptr<Request> request;
    {
      std::lock_guard lock(mutex_);
      const auto it = requests_.find(id);
      if (it == requests_.end() || it->second->owner != owner) {return;}
      request = it->second;
      requests_.erase(it);
      wake();
    }
    abort(*request);
  }

  void retire(const std::shared_ptr<Owner> & owner)
  {
    std::array<std::shared_ptr<Request>, max_requests> retired;
    std::size_t count = 0;
    {
      std::lock_guard lock(mutex_);
      owner->closing = true;
      for (auto it = requests_.begin(); it != requests_.end();) {
        if (it->second->owner == owner) {
          retired[count++] = std::move(it->second);
          it = requests_.erase(it);
        } else {++it;}
      }
      if (count) {wake();}
    }
    for (std::size_t i = 0; i < count; ++i) {abort(*retired[i]);}
    std::unique_lock lock(mutex_);
    drained_.wait(lock, [&] {return owner->callbacks <= CallbackScope::count(owner.get());});
  }

  void stop()
  {
    decltype(requests_) retired;
    {
      std::lock_guard lock(mutex_);
      stopping_ = true;
      retired.swap(requests_);
      wake();
    }
    if (worker_.joinable()) {worker_.join();}
    for (const auto & [id, request] : retired) {(void)id; abort(*request);}
    std::unique_lock lock(mutex_);
    drained_.wait(lock, [&] {return active_ <= CallbackScope::count(nullptr);});
  }

private:
  enum class Completion {lookup, timeout, unsupported, wait_error};

  void wake() noexcept
  {
    tf2_shm::notify(notification_);
    while (eventfd_write(event_, 1) < 0 && errno == EINTR) {}
  }

  static void abort(Request & request)
  {
    disarm(request);
    request.promise.set_exception(std::make_exception_ptr(tf2::LookupException("TF wait cancelled")));
  }

  void finish(Handle id, Completion completion)
  {
    std::shared_ptr<Request> request;
    {
      std::lock_guard lock(mutex_);
      const auto it = requests_.find(id);
      // Exactly one of the TF update, ROS timeout, or cancellation owns delivery.
      if (it == requests_.end()) {return;}
      if (completion == Completion::timeout && it->second->delivery_id) {return;}
      request = std::move(it->second);
      requests_.erase(it);
      ++request->owner->callbacks;
      ++active_;
      wake();
    }
    const CallbackScope scope(request->owner.get());
    disarm(*request);
    try {
      switch (completion) {
        case Completion::lookup:
          request->promise.set_value(reader_.lookupTransform(request->target, request->source,
            request->time));
          break;
        case Completion::timeout: throw tf2::TimeoutException("Timed out waiting for shared TF");
        case Completion::unsupported:
          throw tf2::LookupException("TF2 preload async requires an available futex_waitv syscall");
        case Completion::wait_error:
          throw tf2::LookupException("TF2 preload async failed while waiting for shared TF updates");
      }
    } catch (...) {request->promise.set_exception(std::current_exception());}
    if (request->callback) {
      try {request->callback(request->future);} catch (...) {
        RCLCPP_ERROR(rclcpp::get_logger("tf2_shm_preload"), "TF2 async callback threw an exception");
      }
    }
    {
      std::lock_guard lock(mutex_);
      --request->owner->callbacks;
      --active_;
    }
    drained_.notify_all();
  }

  void schedule(Handle id, Completion completion)
  {
    std::shared_ptr<Request> failed;
    {
      std::lock_guard lock(mutex_);
      const auto it = requests_.find(id);
      if (it == requests_.end() || it->second->delivery_id) {return;}
      const auto weak = weak_from_this();
      try {
        // Use the application's timer interface to hand off to its executor.
        // The worker never runs MessageFilter callbacks itself, and a queued
        // handoff can still be suppressed by cancel or buffer teardown.
        it->second->delivery_id = it->second->timer->createTimer(
          std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME), std::chrono::nanoseconds(1),
          [weak, id, completion](TimerId) {
            if (auto state = weak.lock()) {state->finish(id, completion);}
          });
      } catch (...) {
        failed = it->second;
        requests_.erase(it);
      }
    }
    if (failed) {abort(*failed);}
  }

  void run()
  {
    std::vector<std::shared_ptr<Request>> pending;
    std::vector<Observation> observations;
    std::vector<tf2_shm::Notification> watches;
    pending.reserve(max_requests);
    observations.reserve(max_requests);
    watches.reserve(128);
    for (;;) {
      pending.clear();
      observations.clear();
      watches.clear();
      {
        std::lock_guard lock(mutex_);
        if (stopping_) {return;}
        eventfd_t drained;
        while (eventfd_read(event_, &drained) < 0 && errno == EINTR) {}
        watches.push_back(tf2_shm::observe(notification_));
        for (const auto & [id, request] : requests_) {
          (void)id;
          if (!request->delivery_id) {pending.push_back(request);}
        }
      }
      bool needs_discovery = false;
      for (const auto & request : pending) {
        auto observation = reader_.native().observeLookup(request->target, request->source,
          request->time.time_since_epoch().count());
        if (!observation.retryable) {
          schedule(request->future.getHandle(), Completion::lookup);
          continue;
        }
        needs_discovery |= observation.needs_discovery;
        for (const auto & watch : observation.watches) {
          if (!watch.counter) {continue;}
          const auto old = std::find_if(watches.begin(), watches.end(),
            [&](auto & item) {return item.counter == watch.counter;});
          if (old == watches.end()) {watches.push_back(watch);}
        }
        // Hold snapshots until the syscall returns. A listener restart may
        // otherwise unmap an old ring while its futex is still on the list.
        observations.push_back(std::move(observation));
      }
      // Futex wait vectors are limited to 128 entries, including any old and
      // new registry mappings observed during a concurrent restart. Recheck
      // after a restart rather than dropping a relevant notification address.
      if (watches.size() > 128) {continue;}
      // Before the stable discovery object exists, the worker can wait for
      // its creation using inotify and the same local queue eventfd.
      const auto status = needs_discovery ? tf2_shm::detail::wait_for_discovery(
        discovery_, tf2_shm::Deadline::max(), event_) :
        tf2_shm::wait_many(watches.data(), watches.size(), tf2_shm::Deadline::max());
      if (status == tf2_shm::WaitStatus::unsupported || status == tf2_shm::WaitStatus::error) {
        const auto completion = status == tf2_shm::WaitStatus::unsupported ?
          Completion::unsupported : Completion::wait_error;
        {
          std::lock_guard lock(mutex_);
          failed_ = true;
          pending.clear();
          for (const auto & [id, request] : requests_) {(void)id; pending.push_back(request);}
        }
        for (const auto & request : pending) {
          schedule(request->future.getHandle(), completion);
        }
        return;
      }
    }
  }

  tf2_shm_ros::Buffer & reader_;
  std::string discovery_;
  int event_;
  std::mutex mutex_;
  std::condition_variable drained_;
  std::unordered_map<Handle, std::shared_ptr<Request>> requests_;
  Handle next_{1};
  std::size_t active_{};
  bool stopping_{}, failed_{};
  std::atomic<std::uint32_t> notification_{0};
  std::thread worker_;
};

std::shared_ptr<Scheduler> scheduler()
{
  struct Lifetime
  {
    std::shared_ptr<Scheduler> value = std::make_shared<Scheduler>();
    ~Lifetime() {value->stop();}
  };
  static Lifetime instance;
  return instance.value;
}

// The clock-jump handler is the last Buffer member on the supported TF2
// layouts. Its shared_ptr is therefore released before the buffer's timers
// and mutexes. Preserve the actual handler and use its control block to
// retire shim requests at that earlier boundary, without a destructor hook.
struct RetireOwner
{
  std::shared_ptr<Owner> owner;
  std::weak_ptr<Scheduler> scheduler;
  rclcpp::JumpHandler::SharedPtr original;

  void operator()(rclcpp::JumpHandler *) noexcept
  {
    if (auto service = scheduler.lock()) {service->retire(owner);}
    original.reset();
  }
};
}  // namespace

tf2_ros::TransformStampedFuture tf2_ros::Buffer::waitForTransform(
  const std::string & target, const std::string & source, const tf2::TimePoint & time,
  const tf2::Duration & timeout, TransformReadyCallback callback)
{
  if (!timer_interface_) {throw CreateTimerInterfaceException("TF2 Buffer has no timer interface");}
  const auto observation = tf2_shm_preload::reader().native().observeLookup(target, source,
    time.time_since_epoch().count());
  auto request = std::make_shared<Request>();
  request->target = target;
  request->source = source;
  request->time = time;
  request->callback = std::move(callback);
  const bool valid = !target.empty() && target.front() != '/' && !source.empty() &&
    source.front() != '/';
  if (!valid || !observation.retryable || timeout <= tf2::Duration::zero()) {
    try {
      if (valid && observation.retryable) {
        throw tf2::TimeoutException("Timed out waiting for shared TF");
      }
      request->promise.set_value(tf2_shm_preload::reader().lookupTransform(target, source, time));
    } catch (...) {
      request->future.setHandle(no_request);
      request->promise.set_exception(std::current_exception());
    }
    if (request->callback) {request->callback(request->future);}
    return request->future;
  }
  auto service = scheduler();
  {
    std::lock_guard lock(timer_to_request_map_mutex_);
    if (const auto * existing = std::get_deleter<RetireOwner>(jump_handler_)) {
      request->owner = existing->owner;
    } else {
      request->owner = std::make_shared<Owner>();
      jump_handler_ = rclcpp::JumpHandler::SharedPtr(jump_handler_.get(),
        RetireOwner{request->owner, service, jump_handler_});
    }
    request->timer = timer_interface_;
  }
  return service->enqueue(request, clock_, timeout);
}

void tf2_ros::Buffer::cancel(const TransformStampedFuture & future)
{
  std::shared_ptr<Owner> owner;
  std::shared_ptr<Scheduler> service;
  {
    std::lock_guard lock(timer_to_request_map_mutex_);
    if (const auto * existing = std::get_deleter<RetireOwner>(jump_handler_)) {
      owner = existing->owner;
      service = existing->scheduler.lock();
    }
  }
  if (service) {service->cancel(owner, future.getHandle());}
}
