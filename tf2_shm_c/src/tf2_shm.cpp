// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Translate C handles, poses, and status codes to the native implementation.

#include "tf2_shm_c/tf2_shm.h"

#include <chrono>
#include <iterator>
#include <new>
#include <stdexcept>
#include <system_error>
#include <utility>

#include "tf2_shm_core/buffer.hpp"

struct tf2_shm_buffer
{
  tf2_shm::Buffer impl;
};

struct tf2_shm_writer
{
  tf2_shm::GraphWriter impl;
};

namespace
{
void configure_namespace(tf2_shm::NamespaceOptions & out, const tf2_shm_namespace_options * in)
{
  if (!in) {return;}
  if (in->shm_namespace) {out.shm_namespace = in->shm_namespace;}
  if (in->shm_prefix) {out.shm_prefix = in->shm_prefix;}
  if (in->use_domain_id) {out.domain_id = in->domain_id;}
}

tf2_shm_status status_code(tf2_shm::Status status) noexcept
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

tf2_shm_status status_code(tf2_shm::InsertStatus status) noexcept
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
  }
  return TF2_SHM_INTERNAL_ERROR;
}

// Keep native error exceptions inside the library. Thread cancellation must still unwind.
template<typename Operation>
tf2_shm_status call_native(Operation operation, bool acquiring_writer = false)
{
  try {
    return operation();
  } catch (const std::invalid_argument &) {
    return TF2_SHM_INVALID_ARGUMENT;
  } catch (const std::bad_alloc &) {
    return TF2_SHM_NO_MEMORY;
  } catch (const std::system_error & error) {
    if (acquiring_writer && error.code() == std::errc::resource_unavailable_try_again) {
      return TF2_SHM_NAMESPACE_IN_USE;
    }
    return TF2_SHM_SYSTEM_ERROR;
  } catch (const std::exception &) {
    return TF2_SHM_INTERNAL_ERROR;
  }
}
}  // namespace

const char * tf2_shm_status_string(tf2_shm_status status)
{
  static const char * const messages[] = {
    "ok", "unknown frame", "disconnected frames", "past extrapolation", "future extrapolation",
    "empty history", "buffer busy", "cycle in frame graph", "listener unavailable",
    "shared memory mapping error", "stale frame handle", "buffer stopped", "timeout",
    "invalid argument", "wait error", "cancelled", "older transform", "duplicate transform",
    "conflicting transform", "ring sequence exhausted", "registry full",
    "shared memory budget exceeded", "writer namespace in use", "out of memory",
    "system error", "internal error"
  };
  static_assert(std::size(messages) == TF2_SHM_INTERNAL_ERROR + 1);
  return status >= 0 && static_cast<std::size_t>(status) < std::size(messages) ?
         messages[status] : "unknown status";
}

tf2_shm_status tf2_shm_buffer_open(
  const tf2_shm_namespace_options * options, tf2_shm_buffer ** out)
{
  if (!out) {return TF2_SHM_INVALID_ARGUMENT;}
  *out = nullptr;
  return call_native([&] {
    tf2_shm::BufferOptions native;
    configure_namespace(native, options);
    *out = new tf2_shm_buffer{tf2_shm::Buffer(std::move(native))};
    return TF2_SHM_OK;
  });
}

void tf2_shm_buffer_stop(tf2_shm_buffer * buffer)
{
  if (buffer) {buffer->impl.close();}
}

void tf2_shm_buffer_destroy(tf2_shm_buffer * buffer)
{
  delete buffer;
}

tf2_shm_status tf2_shm_lookup(const tf2_shm_buffer * buffer, const char * target,
  const char * source, int64_t timestamp_ns, int64_t timeout_ns, tf2_shm_pose * out)
{
  if (!buffer || !target || !source || !out || timeout_ns < 0) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&]() -> tf2_shm_status {
    const auto result = buffer->impl.lookupTransform(
      target, source, timestamp_ns, tf2_shm::Buffer::Timeout(timeout_ns));
    if (!result) {return status_code(result.status);}
    const auto & t = result.pose.translation;
    const auto & q = result.pose.rotation;
    *out = {result.timestamp, {t.x(), t.y(), t.z()}, {q.x(), q.y(), q.z(), q.w()}};
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_writer_open(const tf2_shm_writer_options * options, tf2_shm_writer ** out)
{
  if (!out) {return TF2_SHM_INVALID_ARGUMENT;}
  *out = nullptr;
  return call_native([&] {
    tf2_shm::WriterOptions native;
    if (options) {
      configure_namespace(native, &options->namespace_options);
      if (options->max_frames) {native.max_frames = options->max_frames;}
      if (options->default_capacity) {native.default_capacity = options->default_capacity;}
      if (options->liveness_lease_ms) {
        native.liveness_lease = std::chrono::milliseconds(options->liveness_lease_ms);
      }
      native.max_shm_bytes = options->max_shm_bytes;
    }
    *out = new tf2_shm_writer{tf2_shm::GraphWriter(std::move(native))};
    return TF2_SHM_OK;
  }, true);
}

tf2_shm_status tf2_shm_writer_insert(tf2_shm_writer * writer, const char * parent,
  const char * child, const tf2_shm_pose * pose, uint8_t is_static)
{
  if (!writer || !parent || !child || !pose) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto & t = pose->translation;
    const auto & q = pose->quaternion_xyzw;
    const tf2_shm::Pose native{{q[3], q[0], q[1], q[2]}, {t[0], t[1], t[2]}};
    const auto insertion = writer->impl.insert(parent, child, pose->timestamp_ns, native,
        is_static != 0);
    return status_code(insertion.status);
  });
}

tf2_shm_status tf2_shm_writer_heartbeat(tf2_shm_writer * writer)
{
  if (!writer) {return TF2_SHM_INVALID_ARGUMENT;}
  writer->impl.heartbeat();
  return TF2_SHM_OK;
}

tf2_shm_status tf2_shm_writer_reset(tf2_shm_writer * writer)
{
  if (!writer) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    writer->impl.reset();
    return TF2_SHM_OK;
  });
}

void tf2_shm_writer_destroy(tf2_shm_writer * writer)
{
  delete writer;
}
