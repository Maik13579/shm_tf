// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Translate C handles, poses, and status codes to the native implementation.

#include "internal.hpp"

using namespace c_api;

const char * tf2_shm_status_string(tf2_shm_status status)
{
  static const char * const messages[] = {
    "ok", "unknown frame", "disconnected frames", "past extrapolation", "future extrapolation",
    "empty history", "buffer busy", "cycle in frame graph", "listener unavailable",
    "shared memory mapping error", "stale frame handle", "buffer stopped", "timeout",
    "invalid argument", "wait error", "cancelled", "older transform", "duplicate transform",
    "conflicting transform", "ring sequence exhausted", "registry full",
    "shared memory budget exceeded", "writer namespace in use", "out of memory",
    "system error", "internal error", "child reserved for another writer", "input queue full",
    "buffer too small", "pending"
  };
  static_assert(std::size(messages) == TF2_SHM_PENDING + 1);
  return status >= 0 && static_cast<std::size_t>(status) < std::size(messages) ?
         messages[status] : "unknown status";
}

tf2_shm_status tf2_shm_buffer_open(
  const tf2_shm_namespace_options * options, tf2_shm_buffer ** out)
{
  tf2_shm_buffer_options config{};
  if (options) {config.namespace_options = *options;}
  return tf2_shm_buffer_open_with_options(&config, out);
}

void tf2_shm_buffer_stop(tf2_shm_buffer * buffer)
{
  if (!buffer) {return;}
  buffer->impl->close();
  std::lock_guard lock(buffer->mutex);
  if (buffer->waiter) {buffer->waiter->interrupt();}
}

void tf2_shm_buffer_destroy(tf2_shm_buffer * buffer)
{
  tf2_shm_buffer_stop(buffer);
  delete buffer;
}

tf2_shm_status tf2_shm_lookup(const tf2_shm_buffer * buffer, const char * target,
  const char * source, int64_t timestamp_ns, int64_t timeout_ns, tf2_shm_pose * out)
{
  const tf2_shm_query query{target, source, timestamp_ns, nullptr, 0};
  return tf2_shm_lookup_query(buffer, &query, timeout_ns, nullptr, out);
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
  tf2_shm_writer_config config{};
  if (options) {config.options = *options;}
  config.edges = edges;
  config.edge_count = edge_count;
  config.queues = queues;
  config.queue_count = queue_count;
  return tf2_shm_writer_open_configured(&config, out);
}

tf2_shm_status tf2_shm_writer_open_configured(
  const tf2_shm_writer_config * config, tf2_shm_writer ** out)
{
  if (!out) {return TF2_SHM_INVALID_ARGUMENT;}
  *out = nullptr;
  if (!config) {return TF2_SHM_INVALID_ARGUMENT;}
  const auto * options = &config->options;
  const auto * edges = config->edges;
  const auto edge_count = config->edge_count;
  const auto * queues = config->queues;
  const auto queue_count = config->queue_count;
  if ((!queues && queue_count) || (!edges && edge_count) || edge_count > tf2_shm::max_registry_frames) {
    return TF2_SHM_INVALID_ARGUMENT;
  }
  return call_native([&]() -> tf2_shm_status {
    tf2_shm::WriterOptions native;
    native.preallocate_configured = config->preallocate_configured;
    if (!config->capacities && config->capacity_count) {return TF2_SHM_INVALID_ARGUMENT;}
    for (size_t i = 0; i < config->capacity_count; ++i) {
      const auto & entry = config->capacities[i];
      if (!entry.child || !native.capacities.emplace(entry.child, entry.capacity).second) {
        return TF2_SHM_INVALID_ARGUMENT;
      }
    }
    configure_namespace(native, &options->namespace_options);
    if (options->max_frames) {native.max_frames = options->max_frames;}
    if (options->default_capacity) {native.default_capacity = options->default_capacity;}
    if (options->liveness_lease_ms) {
      native.liveness_lease = std::chrono::milliseconds(options->liveness_lease_ms);
    }
    native.max_shm_bytes = options->max_shm_bytes;
    for (size_t i = 0; i < edge_count; ++i) {
      const auto & edge = edges[i];
      if (!edge.parent || !edge.child ||
        !native.direct_writers.emplace(edge.child, edge.parent).second)
      {
        return TF2_SHM_INVALID_ARGUMENT;
      }
      if (edge.capacity && !native.capacities.emplace(edge.child, edge.capacity).second) {
        return TF2_SHM_INVALID_ARGUMENT;
      }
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
        *out = export_queue(queue);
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

static tf2_shm_status insert_batch(tf2_shm_writer * writer,
  const tf2_shm_transform_update * updates, size_t count, tf2_shm_status * results,
  tf2_shm_insertion * details)
{
  if (!writer || (count && (!updates || (!results && !details)))) {
    return TF2_SHM_INVALID_ARGUMENT;
  }
  return call_native([&] {
    const auto inserted = writer->impl.insert_batch(native_batch(updates, count));
    for (size_t i = 0; i < count; ++i) {
      const auto & entry = inserted[i];
      const auto status = entry.error ?
        call_native([&]() -> tf2_shm_status {std::rethrow_exception(entry.error);}) :
        status_code(entry.result.status);
      if (results) {results[i] = status;}
      if (details) {details[i] = {status, entry.result.topology_changed, entry.result.previous};}
    }
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_writer_insert_detailed(tf2_shm_writer * writer,
  const tf2_shm_transform_update * updates, size_t count, tf2_shm_insertion * results)
{
  return insert_batch(writer, updates, count, nullptr, results);
}

tf2_shm_status tf2_shm_writer_insert_batch(tf2_shm_writer * writer,
  const tf2_shm_transform_update * updates, size_t count, tf2_shm_status * results)
{
  return insert_batch(writer, updates, count, results, nullptr);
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

tf2_shm_status tf2_shm_model_merge(tf2_shm_model * model, const tf2_shm_model * other)
{
  if (!model || !other) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    if (model != other) {model->impl.merge(other->impl);}
    return TF2_SHM_OK;
  });
}

size_t tf2_shm_model_size(const tf2_shm_model * model)
{
  return model ? model->impl.transforms().size() : 0;
}

tf2_shm_status tf2_shm_model_get(const tf2_shm_model * model, size_t index,
  tf2_shm_transform_update * out)
{
  if (!model || !out || index >= tf2_shm_model_size(model)) {return TF2_SHM_INVALID_ARGUMENT;}
  const auto & edge = model->impl.transforms()[index];
  *out = {edge.parent.c_str(), edge.child.c_str(), export_pose(edge.pose, edge.timestamp), 1};
  return TF2_SHM_OK;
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
