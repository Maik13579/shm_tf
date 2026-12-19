// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Wait on distinct shared-memory notifications with one worker.

#include "shm_tf_core/async_waiter.hpp"
#include "registry_internal.hpp"

#include <algorithm>
#include <cerrno>
#include <condition_variable>
#include <mutex>
#include <system_error>
#include <thread>
#include <unordered_map>
#include <utility>

#include <sys/eventfd.h>
#include <unistd.h>

namespace shm_tf
{
namespace
{
constexpr std::size_t max_notifications = 128;

struct QueueEvent
{
  std::atomic<std::uint32_t> counter{};
  const int fd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);

  QueueEvent()
  {
    if (fd < 0) {throw std::system_error(errno, std::generic_category(), "eventfd");}
  }

  ~QueueEvent() {close(fd);}

  void signal()
  {
    notify(counter);
    while (eventfd_write(fd, 1) < 0 && errno == EINTR) {}
  }

  void drain()
  {
    eventfd_t value;
    while (eventfd_read(fd, &value) < 0 && errno == EINTR) {}
  }
};

struct Request
{
  AsyncWaiter::Id id;
  Deadline deadline;
  AsyncWaiter::Probe probe;
  AsyncWaiter::Completion complete;
  std::optional<Buffer::LookupObservation> observed;  // Owned by the worker.
};

bool changed(const Notification & watch)
{
  return watch.counter && observe(*watch.counter).observed != watch.observed;
}

struct Queue
{
  explicit Queue(std::string name) : discovery(std::move(name)) {}

  const std::string discovery;
  QueueEvent event;
  std::mutex mutex;
  std::condition_variable ready;
  std::unordered_map<AsyncWaiter::Id, std::shared_ptr<Request>> requests;
  bool stopping{}, fallback{}, refresh{};

  void finish(std::shared_ptr<Request> & entry, std::optional<Result> result)
  {
    // A completion can own this waiter. Release it outside the lock before the
    // worker sleeps again, even if this was the last request in the queue.
    auto request = std::move(entry);
    {
      std::lock_guard lock(mutex);
      if (requests.erase(request->id) == 0) {return;}
    }
    request->complete(std::move(result));
  }

  void run()
  {
    std::vector<std::shared_ptr<Request>> pending;
    std::vector<Notification> watches;
    watches.reserve(max_notifications);
    for (;;) {
      pending.clear();
      watches.clear();
      bool recheck;
      {
        std::unique_lock lock(mutex);
        ready.wait(lock, [&] {return stopping || !requests.empty();});
        if (stopping) {return;}
        event.drain();
        watches.push_back(observe(event.counter));
        recheck = std::exchange(refresh, false);
        for (const auto & [id, request] : requests) {
          (void)id;
          pending.push_back(request);
        }
      }

      auto deadline = Deadline::max();
      bool needs_discovery = false;
      for (auto & request : pending) {
        auto & current = request->observed;
        const bool expired = request->deadline <= std::chrono::steady_clock::now();
        if (expired || recheck || !current || current->needs_discovery ||
          std::any_of(current->watches.begin(), current->watches.end(), changed))
        {
          try {
            current = request->probe();
          } catch (...) {
            finish(request, Result{Status::wait_error});
            continue;
          }
        }
        if (!current->retryable || expired) {
          finish(request, expired && current->retryable ? Result{Status::timeout} : current->result);
          continue;
        }

        const auto initial_size = watches.size();
        for (const auto & watch : current->watches) {
          if (watch.counter && std::none_of(watches.begin(), watches.end(), [&](const auto & entry) {
              return entry.counter == watch.counter;
            }))
          {
            watches.push_back(watch);
          }
        }
        if (watches.size() > max_notifications) {
          watches.resize(initial_size);
          finish(request, std::nullopt);
          continue;
        }
        needs_discovery |= current->needs_discovery;
        deadline = std::min(request->deadline, deadline);
      }

      // Each request retains its observation and the mappings backing its futex
      // addresses. The local event wakes us for queue changes and shutdown.
      const auto status = needs_discovery ?
        detail::wait_for_discovery(discovery, deadline, event.fd) :
        wait_many(watches.data(), watches.size(), deadline);
      if (status == WaitStatus::unsupported || status == WaitStatus::error) {
        pending.clear();
        {
          std::lock_guard lock(mutex);
          fallback = true;
          for (const auto & [id, request] : requests) {
            (void)id;
            pending.push_back(request);
          }
        }
        for (auto & request : pending) {finish(request, std::nullopt);}
        return;
      }
    }
  }
};
}  // namespace

struct AsyncWaiter::Impl
{
  explicit Impl(std::string discovery_name)
  : queue(std::make_shared<Queue>(std::move(discovery_name))),
    thread([data = queue] {data->run();})
  {}

  ~Impl()
  {
    {
      std::lock_guard lock(queue->mutex);
      queue->stopping = true;
      queue->event.signal();
      queue->ready.notify_one();
    }
    // A completion can release the last adapter reference on the worker.
    if (thread.get_id() == std::this_thread::get_id()) {thread.detach();}
    else {thread.join();}
  }

  std::shared_ptr<Queue> queue;
  std::thread thread;
};

AsyncWaiter::AsyncWaiter(std::string discovery_name)
: impl_(std::make_unique<Impl>(std::move(discovery_name))) {}

AsyncWaiter::~AsyncWaiter() = default;

bool AsyncWaiter::supported() noexcept
{
  static const bool available = [] {
      const std::atomic<std::uint32_t> unchanged{};
      const Notification probe{&unchanged, 1};
      return wait_many(&probe, 1, std::chrono::steady_clock::now()) == WaitStatus::changed;
    }();
  return available;
}

AsyncWaiter::Id AsyncWaiter::nextId() noexcept
{
  static std::atomic<Id> next{1};
  return next.fetch_add(1, std::memory_order_relaxed);
}

bool AsyncWaiter::add(Id id, Deadline deadline, Probe probe, Completion complete)
{
  auto & queue = *impl_->queue;
  std::lock_guard lock(queue.mutex);
  if (queue.fallback) {return false;}
  const auto added = queue.requests.emplace(id, std::make_shared<Request>(Request{
    id, deadline, std::move(probe), std::move(complete), {}
  })).second;
  if (added) {
    queue.event.signal();
    queue.ready.notify_one();
  }
  return added;
}

void AsyncWaiter::erase(Id id)
{
  auto & queue = *impl_->queue;
  std::lock_guard lock(queue.mutex);
  if (queue.requests.erase(id)) {queue.event.signal();}
}

void AsyncWaiter::interrupt()
{
  auto & queue = *impl_->queue;
  std::lock_guard lock(queue.mutex);
  queue.refresh = true;
  queue.event.signal();
}
}  // namespace shm_tf
