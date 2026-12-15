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
  tf2_shm::Buffer impl;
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
    case InsertStatus::delegated: return TF2_SHM_DELEGATED;
    case InsertStatus::busy: return TF2_SHM_BUSY;
    case InsertStatus::listener_unavailable: return TF2_SHM_LISTENER_UNAVAILABLE;
    case InsertStatus::stale_handle: return TF2_SHM_STALE_HANDLE;
  }
  return TF2_SHM_INTERNAL_ERROR;
}

tf2_shm_status status_code(tf2_shm::EnqueueStatus status) noexcept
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

tf2_shm::Pose native_pose(const tf2_shm_pose & pose)
{
  const auto & t = pose.translation;
  const auto & q = pose.quaternion_xyzw;
  return {{q[3], q[0], q[1], q[2]}, {t[0], t[1], t[2]}};
}

std::vector<tf2_shm::TransformUpdate> native_batch(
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
    "system error", "internal error", "child reserved for another writer", "input queue full"
  };
  static_assert(std::size(messages) == TF2_SHM_QUEUE_FULL + 1);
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
  return tf2_shm_writer_open_with_direct_edges(options, nullptr, 0, out);
}

tf2_shm_status tf2_shm_writer_open_with_direct_edges(
  const tf2_shm_writer_options * options, const tf2_shm_direct_edge * edges,
  size_t edge_count, tf2_shm_writer ** out)
{
  return tf2_shm_writer_open_with_inputs(options, edges, edge_count, nullptr, 0, out);
}

tf2_shm_status tf2_shm_writer_open_with_inputs(
  const tf2_shm_writer_options * options, const tf2_shm_direct_edge * edges, size_t edge_count,
  const tf2_shm_transform_queue * queues, size_t queue_count, tf2_shm_writer ** out)
{
  if (!out) {return TF2_SHM_INVALID_ARGUMENT;}
  *out = nullptr;
  if ((!queues && queue_count) || (!edges && edge_count) || edge_count > tf2_shm::max_registry_frames) {
    return TF2_SHM_INVALID_ARGUMENT;
  }
  return call_native([&]() -> tf2_shm_status {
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
    for (size_t i = 0; i < edge_count; ++i) {
      const auto & edge = edges[i];
      if (!edge.parent || !edge.child ||
        !native.direct_writers.emplace(edge.child, edge.parent).second)
      {
        return TF2_SHM_INVALID_ARGUMENT;
      }
      if (edge.capacity) {native.capacities.emplace(edge.child, edge.capacity);}
    }
    for (size_t i = 0; i < queue_count; ++i) {
      const auto & queue = queues[i];
      if (!queue.name || !queue.child_prefixes) {return TF2_SHM_INVALID_ARGUMENT;}
      auto [it, ok] = native.transform_writers.try_emplace(queue.name);
      if (!ok) {return TF2_SHM_INVALID_ARGUMENT;}
      auto & config = it->second;
      for (size_t j = 0; j < queue.prefix_count; ++j) {
        if (!queue.child_prefixes[j]) {return TF2_SHM_INVALID_ARGUMENT;}
        config.child_prefixes.emplace_back(queue.child_prefixes[j]);
      }
      if (queue.queue_capacity) {config.queue_capacity = queue.queue_capacity;}
      config.ring_capacity = queue.ring_capacity;
      config.max_children = queue.max_children;
    }
    *out = new tf2_shm_writer{tf2_shm::GraphWriter(std::move(native))};
    return TF2_SHM_OK;
  }, true);
}

tf2_shm_status tf2_shm_writer_queue_stats(
  const tf2_shm_writer * writer, const char * name, tf2_shm_queue_stats * out)
{
  if (!writer || !name || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    for (const auto & queue : writer->impl.queue_stats()) {
      if (queue.name == name) {
        *out = {queue.submitted, queue.depth, queue.high_water, queue.refused, queue.accepted,
          queue.rejected, queue.stale_epoch, queue.discarded, queue.children};
        return TF2_SHM_OK;
      }
    }
    return TF2_SHM_INVALID_ARGUMENT;
  });
}

tf2_shm_status tf2_shm_transform_writer_open(const tf2_shm_namespace_options * options,
  const char * name, tf2_shm_transform_writer ** out)
{
  if (!out) {return TF2_SHM_INVALID_ARGUMENT;}
  *out = nullptr;
  if (!name) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&]() -> tf2_shm_status {
    tf2_shm::NamespaceOptions space;
    configure_namespace(space, options);
    try {
      *out = new tf2_shm_transform_writer{tf2_shm::TransformWriter(space, name)};
    } catch (const std::system_error & error) {
      if (error.code() == std::errc::device_or_resource_busy) {return TF2_SHM_BUSY;}
      if (error.code() == std::errc::no_such_file_or_directory) {
        return TF2_SHM_LISTENER_UNAVAILABLE;
      }
      throw;
    }
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_transform_writer_try_enqueue(tf2_shm_transform_writer * writer,
  const char * parent, const char * child, const tf2_shm_pose * pose)
{
  if (!writer || !parent || !child || !pose) {return TF2_SHM_INVALID_ARGUMENT;}
  return status_code(writer->impl.try_enqueue(parent, child, pose->timestamp_ns, native_pose(*pose)));
}

tf2_shm_status tf2_shm_transform_writer_try_enqueue_static(tf2_shm_transform_writer * writer,
  const char * parent, const char * child, const tf2_shm_pose * pose)
{
  if (!writer || !parent || !child || !pose) {return TF2_SHM_INVALID_ARGUMENT;}
  return status_code(writer->impl.try_enqueue_static(parent, child, native_pose(*pose)));
}

tf2_shm_status tf2_shm_transform_writer_try_enqueue_batch(tf2_shm_transform_writer * writer,
  const tf2_shm_transform_update * updates, size_t count)
{
  if (!writer || (count && !updates)) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {return status_code(writer->impl.try_enqueue_batch(native_batch(updates, count)));});
}

void tf2_shm_transform_writer_destroy(tf2_shm_transform_writer * writer) {delete writer;}

tf2_shm_status tf2_shm_ring_writer_open(const tf2_shm_namespace_options * options,
  const char * parent, const char * child, tf2_shm_ring_writer ** out)
{
  if (!out) {return TF2_SHM_INVALID_ARGUMENT;}
  *out = nullptr;
  if (!parent || !child) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&]() -> tf2_shm_status {
    tf2_shm::NamespaceOptions native;
    configure_namespace(native, options);
    try {
      *out = new tf2_shm_ring_writer{tf2_shm::DirectRingWriter(native, parent, child)};
    } catch (const std::system_error & error) {
      if (error.code() == std::errc::device_or_resource_busy) {return TF2_SHM_BUSY;}
      if (error.code() == std::errc::no_such_file_or_directory) {
        return TF2_SHM_LISTENER_UNAVAILABLE;
      }
      throw;
    }
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_ring_writer_insert(tf2_shm_ring_writer * writer, const tf2_shm_pose * pose)
{
  if (!writer || !pose) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    return status_code(writer->impl.insert(pose->timestamp_ns, native_pose(*pose)));
  });
}

void tf2_shm_ring_writer_destroy(tf2_shm_ring_writer * writer) {delete writer;}

tf2_shm_status tf2_shm_writer_insert(tf2_shm_writer * writer, const char * parent,
  const char * child, const tf2_shm_pose * pose, uint8_t is_static)
{
  if (!writer || !parent || !child || !pose) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto insertion = writer->impl.insert(parent, child, pose->timestamp_ns, native_pose(*pose),
        is_static != 0);
    return status_code(insertion.status);
  });
}

tf2_shm_status tf2_shm_writer_insert_batch(tf2_shm_writer * writer,
  const tf2_shm_transform_update * updates, size_t count, tf2_shm_status * results)
{
  if (!writer || (count && (!updates || !results))) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto inserted = writer->impl.insert_batch(native_batch(updates, count));
    for (size_t i = 0; i < count; ++i) {
      results[i] = inserted[i].error ?
        call_native([&]() -> tf2_shm_status {std::rethrow_exception(inserted[i].error);}) :
        status_code(inserted[i].result.status);
    }
    return TF2_SHM_OK;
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

#ifdef TF2_SHM_WITH_MODEL
int tf2_shm_model_supports(const char * format)
{
  return format && call_native([&] {
    return tf2_shm::Model::supports(format) ? TF2_SHM_OK : TF2_SHM_INVALID_ARGUMENT;
  }) == TF2_SHM_OK;
}

tf2_shm_status tf2_shm_model_create(tf2_shm_model ** out)
{
  if (!out) {return TF2_SHM_INVALID_ARGUMENT;}
  *out = nullptr;
  return call_native([&] {
    *out = new tf2_shm_model;
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_model_load_file(
  tf2_shm_model * model, const char * path, const char * prefix)
{
  if (!model || !path) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    model->impl.merge(tf2_shm::Model::from_file(path, prefix ? prefix : ""));
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_model_load_string(
  tf2_shm_model * model, const char * text, const char * format, const char * prefix)
{
  if (!model || !text || !format) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    model->impl.merge(tf2_shm::Model::from_string(text, format, prefix ? prefix : ""));
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_model_add(tf2_shm_model * model, const char * parent,
  const char * child, const tf2_shm_pose * pose)
{
  if (!model || !parent || !child || !pose) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    model->impl.add(parent, child, native_pose(*pose));
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_model_apply(const tf2_shm_model * model, tf2_shm_writer * writer)
{
  if (!model || !writer) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    model->impl.apply(writer->impl);
    return TF2_SHM_OK;
  });
}

void tf2_shm_model_destroy(tf2_shm_model * model)
{
  delete model;
}
#endif

void tf2_shm_writer_destroy(tf2_shm_writer * writer)
{
  delete writer;
}
