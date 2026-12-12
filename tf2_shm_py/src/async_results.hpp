// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Relay native async results to Python without running Python on the TF worker.

#pragma once

#include <algorithm>
#include <condition_variable>
#include <mutex>
#include <unordered_set>
#include <utility>

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "tf2_shm_core/async_waiter.hpp"

namespace tf2_shm_py
{
class AsyncResults
{
public:
  using Id = tf2_shm::AsyncWaiter::Id;
  using Completed = std::pair<Id, std::optional<tf2_shm::Result>>;

  explicit AsyncResults(std::shared_ptr<tf2_shm::AsyncWaiter> waiter)
  : waiter_(std::move(waiter)) {}

  ~AsyncResults() {close();}

  Id add(const std::shared_ptr<tf2_shm::Buffer> & buffer, std::string target,
    std::string source, tf2_shm::Timestamp source_time, std::string fixed,
    tf2_shm::Timestamp target_time, tf2_shm::Timestamp remaining_ns)
  {
    const auto now = std::chrono::steady_clock::now();
    const auto timeout = tf2_shm::Buffer::Timeout(remaining_ns);
    const auto deadline = timeout >= tf2_shm::Deadline::max() - now ?
      tf2_shm::Deadline::max() : now + timeout;
    const auto id = tf2_shm::AsyncWaiter::nextId();
    std::lock_guard lock(output_->mutex);
    if (!waiter_) {return 0;}
    output_->pending.insert(id);
    try {
      if (waiter_->add(id, deadline,
          [buffer, target = std::move(target), source = std::move(source), source_time,
            fixed = std::move(fixed), target_time] {
            return fixed.empty() ? buffer->observeLookup(target, source, source_time) :
              buffer->observeLookup(target, target_time, source, source_time, fixed);
          },
          [output = output_, id](std::optional<tf2_shm::Result> result) {
            {
              std::lock_guard guard(output->mutex);
              if (!output->pending.erase(id)) {return;}
              output->completed.emplace_back(id, std::move(result));
            }
            output->ready.notify_one();
          }))
      {
        return id;
      }
    } catch (...) {
      output_->pending.erase(id);
      throw;
    }
    output_->pending.erase(id);
    return 0;
  }

  void erase(Id id)
  {
    std::lock_guard lock(output_->mutex);
    if (waiter_ && output_->pending.erase(id)) {waiter_->erase(id);}
  }

  std::vector<Completed> wait()
  {
    std::unique_lock lock(output_->mutex);
    output_->ready.wait(lock, [&] {return !waiter_ || !output_->completed.empty();});
    return std::exchange(output_->completed, {});
  }

  void close()
  {
    std::shared_ptr<tf2_shm::AsyncWaiter> waiter;
    {
      std::lock_guard lock(output_->mutex);
      if (!waiter_) {return;}
      waiter = std::move(waiter_);
      for (const auto id : output_->pending) {
        waiter->erase(id);
        output_->completed.emplace_back(id, tf2_shm::Result{tf2_shm::Status::stopped});
      }
      output_->pending.clear();
    }
    output_->ready.notify_one();
    // Joining the worker may wait for a completion to take the output mutex.
    waiter.reset();
  }

private:
  struct Output
  {
    std::mutex mutex;
    std::condition_variable ready;
    std::unordered_set<Id> pending;
    std::vector<Completed> completed;
  };

  const std::shared_ptr<Output> output_ = std::make_shared<Output>();
  std::shared_ptr<tf2_shm::AsyncWaiter> waiter_;
};

inline void expose_async(pybind11::module_ & module)
{
  namespace py = pybind11;
  module.def("futex_waitv_supported", &tf2_shm::AsyncWaiter::supported,
    "Check whether futex_waitv is usable in this process without starting a worker.");
  py::class_<AsyncResults>(module, "AsyncResults")
  .def_static("start", [](const tf2_shm::Buffer & buffer) {
      auto waiter = buffer.asyncWaiter();
      return waiter ? std::make_unique<AsyncResults>(std::move(waiter)) : nullptr;
    }, py::call_guard<py::gil_scoped_release>())
  .def("add", &AsyncResults::add, py::call_guard<py::gil_scoped_release>())
  .def("erase", &AsyncResults::erase, py::call_guard<py::gil_scoped_release>())
  .def("wait", &AsyncResults::wait, py::call_guard<py::gil_scoped_release>())
  .def("close", &AsyncResults::close, py::call_guard<py::gil_scoped_release>());
}
}  // namespace tf2_shm_py
