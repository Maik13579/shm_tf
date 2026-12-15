// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include "tf2_shm_c/tf2_shm.h"

#include <algorithm>
#include <chrono>
#include <iterator>
#include <memory>
#include <mutex>
#include <new>
#include <stdexcept>
#include <system_error>
#include <utility>

#include "tf2_shm_core/async_waiter.hpp"
#include "tf2_shm_core/buffer.hpp"
#include "tf2_shm_core/direct_ring_writer.hpp"
#include "tf2_shm_core/transform_writer.hpp"

#ifdef TF2_SHM_WITH_MODEL
#include "tf2_shm_c/model.h"
#include "tf2_shm_model/model.hpp"

struct tf2_shm_model
{
  tf2_shm::Model impl;
};
#endif

struct tf2_shm_buffer
{
  explicit tf2_shm_buffer(tf2_shm::BufferOptions options)
  : impl(std::make_shared<tf2_shm::Buffer>(std::move(options))) {}

  std::shared_ptr<tf2_shm::Buffer> impl;
  mutable std::mutex mutex;
  mutable std::shared_ptr<tf2_shm::AsyncWaiter> waiter;
};

struct tf2_shm_cancellation
{
  tf2_shm::Cancellation impl;
};

struct tf2_shm_writer
{
  tf2_shm::GraphWriter impl;
};

struct tf2_shm_transform_writer
{
  tf2_shm::TransformWriter impl;
};

struct tf2_shm_ring_writer
{
  tf2_shm::DirectRingWriter impl;
};

namespace c_api
{
inline void configure_namespace(tf2_shm::NamespaceOptions & out, const tf2_shm_namespace_options * in)
{
  if (!in) {return;}
  if (in->shm_namespace) {out.shm_namespace = in->shm_namespace;}
  if (in->shm_prefix) {out.shm_prefix = in->shm_prefix;}
  if (in->use_domain_id) {out.domain_id = in->domain_id;}
}

inline tf2_shm_status status_code(tf2_shm::Status status) noexcept
{
  using tf2_shm::Status;
  switch (status) {
    case Status::ok: return TF2_SHM_OK;
    case Status::unknown_frame: return TF2_SHM_UNKNOWN_FRAME;
    case Status::disconnected: return TF2_SHM_DISCONNECTED;
    case Status::past: return TF2_SHM_PAST;
    case Status::future: return TF2_SHM_FUTURE;
    case Status::empty: return TF2_SHM_EMPTY;
    case Status::busy: return TF2_SHM_BUSY;
    case Status::cycle: return TF2_SHM_CYCLE;
    case Status::listener_unavailable: return TF2_SHM_LISTENER_UNAVAILABLE;
    case Status::mapping_error: return TF2_SHM_MAPPING_ERROR;
    case Status::stale_handle: return TF2_SHM_STALE_HANDLE;
    case Status::stopped: return TF2_SHM_STOPPED;
    case Status::timeout: return TF2_SHM_TIMEOUT;
    case Status::invalid_argument: return TF2_SHM_INVALID_ARGUMENT;
    case Status::wait_error: return TF2_SHM_WAIT_ERROR;
    case Status::cancelled: return TF2_SHM_CANCELLED;
  }
  return TF2_SHM_INTERNAL_ERROR;
}

inline tf2_shm_status status_code(tf2_shm::InsertStatus status) noexcept
{
  using tf2_shm::InsertStatus;
  switch (status) {
    case InsertStatus::accepted: return TF2_SHM_OK;
    case InsertStatus::older: return TF2_SHM_OLDER;
    case InsertStatus::duplicate: return TF2_SHM_DUPLICATE;
    case InsertStatus::conflict: return TF2_SHM_CONFLICT;
    case InsertStatus::invalid: return TF2_SHM_INVALID_ARGUMENT;
    case InsertStatus::exhausted: return TF2_SHM_EXHAUSTED;
    case InsertStatus::registry_full: return TF2_SHM_REGISTRY_FULL;
    case InsertStatus::shm_budget_exceeded: return TF2_SHM_SHM_BUDGET_EXCEEDED;
    case InsertStatus::delegated: return TF2_SHM_DELEGATED;
    case InsertStatus::busy: return TF2_SHM_BUSY;
    case InsertStatus::listener_unavailable: return TF2_SHM_LISTENER_UNAVAILABLE;
    case InsertStatus::stale_handle: return TF2_SHM_STALE_HANDLE;
  }
  return TF2_SHM_INTERNAL_ERROR;
}

inline tf2_shm_status status_code(tf2_shm::EnqueueStatus status) noexcept
{
  using tf2_shm::EnqueueStatus;
  switch (status) {
    case EnqueueStatus::queued: return TF2_SHM_OK;
    case EnqueueStatus::full: return TF2_SHM_QUEUE_FULL;
    case EnqueueStatus::invalid: return TF2_SHM_INVALID_ARGUMENT;
    case EnqueueStatus::busy: return TF2_SHM_BUSY;
    case EnqueueStatus::listener_unavailable: return TF2_SHM_LISTENER_UNAVAILABLE;
    case EnqueueStatus::stale_handle: return TF2_SHM_STALE_HANDLE;
  }
  return TF2_SHM_INTERNAL_ERROR;
}

inline tf2_shm::Pose native_pose(const tf2_shm_pose & pose)
{
  const auto & t = pose.translation;
  const auto & q = pose.quaternion_xyzw;
  return {{q[3], q[0], q[1], q[2]}, {t[0], t[1], t[2]}};
}

inline std::vector<tf2_shm::TransformUpdate> native_batch(
  const tf2_shm_transform_update * updates, size_t count)
{
  std::vector<tf2_shm::TransformUpdate> native;
  native.reserve(count);
  for (size_t i = 0; i < count; ++i) {
    const auto & update = updates[i];
    const bool named = update.parent && update.child;
    native.push_back({named ? update.parent : "", named ? update.child : "",
        update.pose.timestamp_ns, native_pose(update.pose), update.is_static != 0});
  }
  return native;
}

// Keep native error exceptions inside the library. Thread cancellation must still unwind.
template<typename Operation>
tf2_shm_status call_native(Operation operation, bool acquiring_writer = false)
{
  try {
    return operation();
#ifdef TF2_SHM_WITH_MODEL
  } catch (const tf2_shm::ModelWriteError & error) {
    return status_code(error.status);
#endif
  } catch (const std::invalid_argument &) {
    return TF2_SHM_INVALID_ARGUMENT;
  } catch (const std::out_of_range &) {
    return TF2_SHM_INVALID_ARGUMENT;
  } catch (const std::bad_alloc &) {
    return TF2_SHM_NO_MEMORY;
  } catch (const std::system_error & error) {
    if (acquiring_writer && error.code() == std::errc::resource_unavailable_try_again) {
      return TF2_SHM_NAMESPACE_IN_USE;
    }
    if (error.code() == std::errc::timed_out) {return TF2_SHM_TIMEOUT;}
    return TF2_SHM_SYSTEM_ERROR;
  } catch (const std::exception &) {
    return TF2_SHM_INTERNAL_ERROR;
  }
}

inline tf2_shm_queue_stats export_queue(const tf2_shm::QueueStats & queue)
{
  return {queue.submitted, queue.depth, queue.high_water, queue.refused, queue.accepted,
    queue.rejected, queue.stale_epoch, queue.discarded, queue.children};
}

inline tf2_shm_pose export_pose(const tf2_shm::Pose & pose, int64_t stamp)
{
  const auto & t = pose.translation;
  const auto & q = pose.rotation;
  return {stamp, {t.x(), t.y(), t.z()}, {q.x(), q.y(), q.z(), q.w()}};
}

inline tf2_shm_status export_result(const tf2_shm::Result & result, tf2_shm_pose * out)
{
  if (result) {*out = export_pose(result.pose, result.timestamp);}
  return status_code(result.status);
}

inline bool valid(const tf2_shm_query * query)
{
  return query && query->target && query->source;
}

inline tf2_shm::Deadline deadline(int64_t timeout)
{
  const auto now = std::chrono::steady_clock::now();
  return now + std::min(tf2_shm::Deadline::max() - now, std::chrono::nanoseconds(timeout));
}
}  // namespace c_api
