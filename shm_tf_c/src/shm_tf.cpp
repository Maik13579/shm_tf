// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Translate C handles, poses, and status codes to the native implementation.

#include "internal.hpp"

using namespace c_api;

const char * shm_tf_status_string(shm_tf_status status)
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
  static_assert(std::size(messages) == SHM_TF_PENDING + 1);
  return status >= 0 && static_cast<std::size_t>(status) < std::size(messages) ?
         messages[status] : "unknown status";
}

shm_tf_status shm_tf_buffer_open(
  const shm_tf_namespace_options * options, shm_tf_buffer ** out)
{
  shm_tf_buffer_options config{};
  if (options) {config.namespace_options = *options;}
  return shm_tf_buffer_open_with_options(&config, out);
}

void shm_tf_buffer_stop(shm_tf_buffer * buffer)
{
  if (!buffer) {return;}
  buffer->impl->close();
  std::lock_guard lock(buffer->mutex);
  if (buffer->waiter) {buffer->waiter->interrupt();}
}

void shm_tf_buffer_destroy(shm_tf_buffer * buffer)
{
  shm_tf_buffer_stop(buffer);
  delete buffer;
}

shm_tf_status shm_tf_lookup(const shm_tf_buffer * buffer, const char * target,
  const char * source, int64_t timestamp_ns, int64_t timeout_ns, shm_tf_pose * out)
{
  const shm_tf_query query{target, source, timestamp_ns, nullptr, 0};
  return shm_tf_lookup_query(buffer, &query, timeout_ns, nullptr, out);
}

shm_tf_status shm_tf_writer_open(const shm_tf_writer_options * options, shm_tf_writer ** out)
{
  return shm_tf_writer_open_with_direct_edges(options, nullptr, 0, out);
}

shm_tf_status shm_tf_writer_open_with_direct_edges(
  const shm_tf_writer_options * options, const shm_tf_direct_edge * edges,
  size_t edge_count, shm_tf_writer ** out)
{
  return shm_tf_writer_open_with_inputs(options, edges, edge_count, nullptr, 0, out);
}

shm_tf_status shm_tf_writer_open_with_inputs(
  const shm_tf_writer_options * options, const shm_tf_direct_edge * edges, size_t edge_count,
  const shm_tf_transform_queue * queues, size_t queue_count, shm_tf_writer ** out)
{
  shm_tf_writer_config config{};
  if (options) {config.options = *options;}
  config.edges = edges;
  config.edge_count = edge_count;
  config.queues = queues;
  config.queue_count = queue_count;
  return shm_tf_writer_open_configured(&config, out);
}

shm_tf_status shm_tf_writer_open_configured(
  const shm_tf_writer_config * config, shm_tf_writer ** out)
{
  if (!out) {return SHM_TF_INVALID_ARGUMENT;}
  *out = nullptr;
  if (!config) {return SHM_TF_INVALID_ARGUMENT;}
  const auto * options = &config->options;
  const auto * edges = config->edges;
  const auto edge_count = config->edge_count;
  const auto * queues = config->queues;
  const auto queue_count = config->queue_count;
  if ((!queues && queue_count) || (!edges && edge_count) || edge_count > shm_tf::max_registry_frames) {
    return SHM_TF_INVALID_ARGUMENT;
  }
  return call_native([&]() -> shm_tf_status {
    shm_tf::WriterOptions native;
    native.preallocate_configured = config->preallocate_configured;
    if (!config->capacities && config->capacity_count) {return SHM_TF_INVALID_ARGUMENT;}
    for (size_t i = 0; i < config->capacity_count; ++i) {
      const auto & entry = config->capacities[i];
      if (!entry.child || !native.capacities.emplace(entry.child, entry.capacity).second) {
        return SHM_TF_INVALID_ARGUMENT;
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
        return SHM_TF_INVALID_ARGUMENT;
      }
      if (edge.capacity && !native.capacities.emplace(edge.child, edge.capacity).second) {
        return SHM_TF_INVALID_ARGUMENT;
      }
    }
    for (size_t i = 0; i < queue_count; ++i) {
      const auto & queue = queues[i];
      if (!queue.name || !queue.child_prefixes) {return SHM_TF_INVALID_ARGUMENT;}
      auto [it, ok] = native.transform_writers.try_emplace(queue.name);
      if (!ok) {return SHM_TF_INVALID_ARGUMENT;}
      auto & config = it->second;
      for (size_t j = 0; j < queue.prefix_count; ++j) {
        if (!queue.child_prefixes[j]) {return SHM_TF_INVALID_ARGUMENT;}
        config.child_prefixes.emplace_back(queue.child_prefixes[j]);
      }
      if (queue.queue_capacity) {config.queue_capacity = queue.queue_capacity;}
      config.ring_capacity = queue.ring_capacity;
      config.max_children = queue.max_children;
    }
    *out = new shm_tf_writer{shm_tf::GraphWriter(std::move(native))};
    return SHM_TF_OK;
  }, true);
}

shm_tf_status shm_tf_writer_queue_stats(
  const shm_tf_writer * writer, const char * name, shm_tf_queue_stats * out)
{
  if (!writer || !name || !out) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    for (const auto & queue : writer->impl.queue_stats()) {
      if (queue.name == name) {
        *out = export_queue(queue);
        return SHM_TF_OK;
      }
    }
    return SHM_TF_INVALID_ARGUMENT;
  });
}

shm_tf_status shm_tf_transform_writer_open(const shm_tf_namespace_options * options,
  const char * name, shm_tf_transform_writer ** out)
{
  if (!out) {return SHM_TF_INVALID_ARGUMENT;}
  *out = nullptr;
  if (!name) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&]() -> shm_tf_status {
    shm_tf::NamespaceOptions space;
    configure_namespace(space, options);
    try {
      *out = new shm_tf_transform_writer{shm_tf::TransformWriter(space, name)};
    } catch (const std::system_error & error) {
      if (error.code() == std::errc::device_or_resource_busy) {return SHM_TF_BUSY;}
      if (error.code() == std::errc::no_such_file_or_directory) {
        return SHM_TF_LISTENER_UNAVAILABLE;
      }
      throw;
    }
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_transform_writer_try_enqueue(shm_tf_transform_writer * writer,
  const char * parent, const char * child, const shm_tf_pose * pose)
{
  if (!writer || !parent || !child || !pose) {return SHM_TF_INVALID_ARGUMENT;}
  return status_code(writer->impl.try_enqueue(parent, child, pose->timestamp_ns, native_pose(*pose)));
}

shm_tf_status shm_tf_transform_writer_try_enqueue_static(shm_tf_transform_writer * writer,
  const char * parent, const char * child, const shm_tf_pose * pose)
{
  if (!writer || !parent || !child || !pose) {return SHM_TF_INVALID_ARGUMENT;}
  return status_code(writer->impl.try_enqueue_static(parent, child, native_pose(*pose)));
}

shm_tf_status shm_tf_transform_writer_try_enqueue_batch(shm_tf_transform_writer * writer,
  const shm_tf_transform_update * updates, size_t count)
{
  if (!writer || (count && !updates)) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {return status_code(writer->impl.try_enqueue_batch(native_batch(updates, count)));});
}

void shm_tf_transform_writer_destroy(shm_tf_transform_writer * writer) {delete writer;}

shm_tf_status shm_tf_ring_writer_open(const shm_tf_namespace_options * options,
  const char * parent, const char * child, shm_tf_ring_writer ** out)
{
  if (!out) {return SHM_TF_INVALID_ARGUMENT;}
  *out = nullptr;
  if (!parent || !child) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&]() -> shm_tf_status {
    shm_tf::NamespaceOptions native;
    configure_namespace(native, options);
    try {
      *out = new shm_tf_ring_writer{shm_tf::DirectRingWriter(native, parent, child)};
    } catch (const std::system_error & error) {
      if (error.code() == std::errc::device_or_resource_busy) {return SHM_TF_BUSY;}
      if (error.code() == std::errc::no_such_file_or_directory) {
        return SHM_TF_LISTENER_UNAVAILABLE;
      }
      throw;
    }
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_ring_writer_insert(shm_tf_ring_writer * writer, const shm_tf_pose * pose)
{
  if (!writer || !pose) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    return status_code(writer->impl.insert(pose->timestamp_ns, native_pose(*pose)));
  });
}

void shm_tf_ring_writer_destroy(shm_tf_ring_writer * writer) {delete writer;}

shm_tf_status shm_tf_writer_insert(shm_tf_writer * writer, const char * parent,
  const char * child, const shm_tf_pose * pose, uint8_t is_static)
{
  if (!writer || !parent || !child || !pose) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto insertion = writer->impl.insert(parent, child, pose->timestamp_ns, native_pose(*pose),
        is_static != 0);
    return status_code(insertion.status);
  });
}

static shm_tf_status insert_batch(shm_tf_writer * writer,
  const shm_tf_transform_update * updates, size_t count, shm_tf_status * results,
  shm_tf_insertion * details)
{
  if (!writer || (count && (!updates || (!results && !details)))) {
    return SHM_TF_INVALID_ARGUMENT;
  }
  return call_native([&] {
    const auto inserted = writer->impl.insert_batch(native_batch(updates, count));
    for (size_t i = 0; i < count; ++i) {
      const auto & entry = inserted[i];
      const auto status = entry.error ?
        call_native([&]() -> shm_tf_status {std::rethrow_exception(entry.error);}) :
        status_code(entry.result.status);
      if (results) {results[i] = status;}
      if (details) {details[i] = {status, entry.result.topology_changed, entry.result.previous};}
    }
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_writer_insert_detailed(shm_tf_writer * writer,
  const shm_tf_transform_update * updates, size_t count, shm_tf_insertion * results)
{
  return insert_batch(writer, updates, count, nullptr, results);
}

shm_tf_status shm_tf_writer_insert_batch(shm_tf_writer * writer,
  const shm_tf_transform_update * updates, size_t count, shm_tf_status * results)
{
  return insert_batch(writer, updates, count, results, nullptr);
}

shm_tf_status shm_tf_writer_heartbeat(shm_tf_writer * writer)
{
  if (!writer) {return SHM_TF_INVALID_ARGUMENT;}
  writer->impl.heartbeat();
  return SHM_TF_OK;
}

shm_tf_status shm_tf_writer_reset(shm_tf_writer * writer)
{
  if (!writer) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    writer->impl.reset();
    return SHM_TF_OK;
  });
}

#ifdef SHM_TF_WITH_MODEL
int shm_tf_model_supports(const char * format)
{
  return format && call_native([&] {
    return shm_tf::Model::supports(format) ? SHM_TF_OK : SHM_TF_INVALID_ARGUMENT;
  }) == SHM_TF_OK;
}

shm_tf_status shm_tf_model_create(shm_tf_model ** out)
{
  if (!out) {return SHM_TF_INVALID_ARGUMENT;}
  *out = nullptr;
  return call_native([&] {
    *out = new shm_tf_model;
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_model_load_file(
  shm_tf_model * model, const char * path, const char * prefix)
{
  if (!model || !path) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    model->impl.merge(shm_tf::Model::from_file(path, prefix ? prefix : ""));
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_model_load_string(
  shm_tf_model * model, const char * text, const char * format, const char * prefix)
{
  if (!model || !text || !format) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    model->impl.merge(shm_tf::Model::from_string(text, format, prefix ? prefix : ""));
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_model_add(shm_tf_model * model, const char * parent,
  const char * child, const shm_tf_pose * pose)
{
  if (!model || !parent || !child || !pose) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    model->impl.add(parent, child, native_pose(*pose));
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_model_merge(shm_tf_model * model, const shm_tf_model * other)
{
  if (!model || !other) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    if (model != other) {model->impl.merge(other->impl);}
    return SHM_TF_OK;
  });
}

size_t shm_tf_model_size(const shm_tf_model * model)
{
  return model ? model->impl.transforms().size() : 0;
}

shm_tf_status shm_tf_model_get(const shm_tf_model * model, size_t index,
  shm_tf_transform_update * out)
{
  if (!model || !out || index >= shm_tf_model_size(model)) {return SHM_TF_INVALID_ARGUMENT;}
  const auto & edge = model->impl.transforms()[index];
  *out = {edge.parent.c_str(), edge.child.c_str(), export_pose(edge.pose, edge.timestamp), 1};
  return SHM_TF_OK;
}

shm_tf_status shm_tf_model_apply(const shm_tf_model * model, shm_tf_writer * writer)
{
  if (!model || !writer) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    model->impl.apply(writer->impl);
    return SHM_TF_OK;
  });
}

void shm_tf_model_destroy(shm_tf_model * model)
{
  delete model;
}
#endif

void shm_tf_writer_destroy(shm_tf_writer * writer)
{
  delete writer;
}
