// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include "shm_tf_c/shm_tf.h"

#include <algorithm>
#include <chrono>
#include <iterator>
#include <memory>
#include <mutex>
#include <new>
#include <stdexcept>
#include <system_error>
#include <utility>

#include "shm_tf_core/async_waiter.hpp"
#include "shm_tf_core/buffer.hpp"
#include "shm_tf_core/direct_ring_writer.hpp"
#include "shm_tf_core/transform_writer.hpp"

#ifdef SHM_TF_WITH_MODEL
#include "shm_tf_c/model.h"
#include "shm_tf_model/model.hpp"

struct shm_tf_model
{
  shm_tf::Model impl;
};
#endif

struct shm_tf_buffer
{
  explicit shm_tf_buffer(shm_tf::BufferOptions options)
  : impl(std::make_shared<shm_tf::Buffer>(std::move(options))) {}

  std::shared_ptr<shm_tf::Buffer> impl;
  mutable std::mutex mutex;
  mutable std::shared_ptr<shm_tf::AsyncWaiter> waiter;
};

struct shm_tf_cancellation
{
  shm_tf::Cancellation impl;
};

struct shm_tf_writer
{
  shm_tf::GraphWriter impl;
};

struct shm_tf_transform_writer
{
  shm_tf::TransformWriter impl;
};

struct shm_tf_ring_writer
{
  shm_tf::DirectRingWriter impl;
};

namespace c_api
{
inline void configure_namespace(shm_tf::NamespaceOptions & out, const shm_tf_namespace_options * in)
{
  if (!in) {return;}
  if (in->shm_namespace) {out.shm_namespace = in->shm_namespace;}
  if (in->shm_prefix) {out.shm_prefix = in->shm_prefix;}
  if (in->use_domain_id) {out.domain_id = in->domain_id;}
}

inline shm_tf_status status_code(shm_tf::Status status) noexcept
{
  using shm_tf::Status;
  switch (status) {
    case Status::ok: return SHM_TF_OK;
    case Status::unknown_frame: return SHM_TF_UNKNOWN_FRAME;
    case Status::disconnected: return SHM_TF_DISCONNECTED;
    case Status::past: return SHM_TF_PAST;
    case Status::future: return SHM_TF_FUTURE;
    case Status::empty: return SHM_TF_EMPTY;
    case Status::busy: return SHM_TF_BUSY;
    case Status::cycle: return SHM_TF_CYCLE;
    case Status::listener_unavailable: return SHM_TF_LISTENER_UNAVAILABLE;
    case Status::mapping_error: return SHM_TF_MAPPING_ERROR;
    case Status::stale_handle: return SHM_TF_STALE_HANDLE;
    case Status::stopped: return SHM_TF_STOPPED;
    case Status::timeout: return SHM_TF_TIMEOUT;
    case Status::invalid_argument: return SHM_TF_INVALID_ARGUMENT;
    case Status::wait_error: return SHM_TF_WAIT_ERROR;
    case Status::cancelled: return SHM_TF_CANCELLED;
  }
  return SHM_TF_INTERNAL_ERROR;
}

inline shm_tf_status status_code(shm_tf::InsertStatus status) noexcept
{
  using shm_tf::InsertStatus;
  switch (status) {
    case InsertStatus::accepted: return SHM_TF_OK;
    case InsertStatus::older: return SHM_TF_OLDER;
    case InsertStatus::duplicate: return SHM_TF_DUPLICATE;
    case InsertStatus::conflict: return SHM_TF_CONFLICT;
    case InsertStatus::invalid: return SHM_TF_INVALID_ARGUMENT;
    case InsertStatus::exhausted: return SHM_TF_EXHAUSTED;
    case InsertStatus::registry_full: return SHM_TF_REGISTRY_FULL;
    case InsertStatus::shm_budget_exceeded: return SHM_TF_SHM_BUDGET_EXCEEDED;
    case InsertStatus::delegated: return SHM_TF_DELEGATED;
    case InsertStatus::busy: return SHM_TF_BUSY;
    case InsertStatus::listener_unavailable: return SHM_TF_LISTENER_UNAVAILABLE;
    case InsertStatus::stale_handle: return SHM_TF_STALE_HANDLE;
  }
  return SHM_TF_INTERNAL_ERROR;
}

inline shm_tf_status status_code(shm_tf::EnqueueStatus status) noexcept
{
  using shm_tf::EnqueueStatus;
  switch (status) {
    case EnqueueStatus::queued: return SHM_TF_OK;
    case EnqueueStatus::full: return SHM_TF_QUEUE_FULL;
    case EnqueueStatus::invalid: return SHM_TF_INVALID_ARGUMENT;
    case EnqueueStatus::busy: return SHM_TF_BUSY;
    case EnqueueStatus::listener_unavailable: return SHM_TF_LISTENER_UNAVAILABLE;
    case EnqueueStatus::stale_handle: return SHM_TF_STALE_HANDLE;
  }
  return SHM_TF_INTERNAL_ERROR;
}

inline shm_tf::Pose native_pose(const shm_tf_pose & pose)
{
  const auto & t = pose.translation;
  const auto & q = pose.quaternion_xyzw;
  return {{q[3], q[0], q[1], q[2]}, {t[0], t[1], t[2]}};
}

inline std::vector<shm_tf::TransformUpdate> native_batch(
  const shm_tf_transform_update * updates, size_t count)
{
  std::vector<shm_tf::TransformUpdate> native;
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
shm_tf_status call_native(Operation operation, bool acquiring_writer = false)
{
  try {
    return operation();
#ifdef SHM_TF_WITH_MODEL
  } catch (const shm_tf::ModelWriteError & error) {
    return status_code(error.status);
#endif
  } catch (const std::invalid_argument &) {
    return SHM_TF_INVALID_ARGUMENT;
  } catch (const std::out_of_range &) {
    return SHM_TF_INVALID_ARGUMENT;
  } catch (const std::bad_alloc &) {
    return SHM_TF_NO_MEMORY;
  } catch (const std::system_error & error) {
    if (acquiring_writer && error.code() == std::errc::resource_unavailable_try_again) {
      return SHM_TF_NAMESPACE_IN_USE;
    }
    if (error.code() == std::errc::timed_out) {return SHM_TF_TIMEOUT;}
    return SHM_TF_SYSTEM_ERROR;
  } catch (const std::exception &) {
    return SHM_TF_INTERNAL_ERROR;
  }
}

inline shm_tf_queue_stats export_queue(const shm_tf::QueueStats & queue)
{
  return {queue.submitted, queue.depth, queue.high_water, queue.refused, queue.accepted,
    queue.rejected, queue.stale_epoch, queue.discarded, queue.children};
}

inline shm_tf_pose export_pose(const shm_tf::Pose & pose, int64_t stamp)
{
  const auto & t = pose.translation;
  const auto & q = pose.rotation;
  return {stamp, {t.x(), t.y(), t.z()}, {q.x(), q.y(), q.z(), q.w()}};
}

inline shm_tf_status export_result(const shm_tf::Result & result, shm_tf_pose * out)
{
  if (result) {*out = export_pose(result.pose, result.timestamp);}
  return status_code(result.status);
}

inline bool valid(const shm_tf_query * query)
{
  return query && query->target && query->source;
}

inline shm_tf::Deadline deadline(int64_t timeout)
{
  const auto now = std::chrono::steady_clock::now();
  return now + std::min(shm_tf::Deadline::max() - now, std::chrono::nanoseconds(timeout));
}
}  // namespace c_api
