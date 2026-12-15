// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "internal.hpp"

using namespace c_api;

namespace
{
template<size_t N>
void copy_name(char (&out)[N], const std::string & value)
{
  if (value.size() >= N) {throw std::length_error("frame name exceeds C ABI");}
  std::copy_n(value.c_str(), value.size() + 1, out);
}

tf2_shm_frame_info describe_frame(const tf2_shm::FrameInfo & f)
{
  tf2_shm_frame_info result{f.id, f.parent, f.version, {}, {}, f.capacity, f.shm_offset,
    f.shm_size, f.is_static, f.has_buffer};
  copy_name(result.name, f.name);
  copy_name(result.shm_name, f.shm_name);
  return result;
}

tf2_shm_frame_stats stats(const tf2_shm::FrameStats & s)
{
  return {s.out_of_order, s.retained, s.wake_calls, s.woken, s.oldest, s.newest};
}

tf2_shm_status export_frames(const std::vector<tf2_shm::FrameInfo> & frames,
  tf2_shm_frame_info * out, size_t capacity, size_t * count)
{
  *count = frames.size();
  if (capacity < *count) {return TF2_SHM_BUFFER_TOO_SMALL;}
  std::transform(frames.begin(), frames.end(), out, describe_frame);
  return TF2_SHM_OK;
}
}  // namespace

tf2_shm_status tf2_shm_get_buffer_info(const tf2_shm_buffer * buffer, tf2_shm_buffer_info * out,
  uint32_t * incompatible_abi)
{
  if (!buffer || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    tf2_shm::Buffer::BufferInfo info;
    std::optional<uint32_t> abi;
    const auto status = buffer->impl->bufferInfo(info, &abi);
    if (incompatible_abi) {*incompatible_abi = abi.value_or(0);}
    if (status == tf2_shm::Status::ok) {
      *out = {{info.instance, info.revision}, info.max_frames, info.known_frames,
        info.static_frames, info.dynamic_frames, info.registry_bytes,
        info.published_ring_bytes, info.reserved_shm_bytes};
    }
    return status_code(status);
  });
}

tf2_shm_status tf2_shm_frame_topology(const tf2_shm_buffer * buffer, tf2_shm_frame_info * out,
  size_t capacity, size_t * count)
{
  if (!buffer || !count || (capacity && !out)) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    std::vector<tf2_shm::FrameInfo> frames;
    const auto status = buffer->impl->frameTopology(frames);
    if (status != tf2_shm::Status::ok) {return status_code(status);}
    return export_frames(frames, out, capacity, count);
  });
}

tf2_shm_status tf2_shm_frame_chain(const tf2_shm_buffer * buffer, const tf2_shm_query * q,
  tf2_shm_frame_name * out, size_t capacity, size_t * count)
{
  if (!buffer || !valid(q) || !count || (capacity && !out)) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&]() -> tf2_shm_status {
    std::vector<std::string> frames;
    const auto status = buffer->impl->frameChain(q->target,
        q->fixed ? q->target_time_ns : q->source_time_ns, q->source, q->source_time_ns,
        q->fixed ? q->fixed : q->target, frames);
    if (status != tf2_shm::Status::ok) {return status_code(status);}
    *count = frames.size();
    if (capacity < *count) {return TF2_SHM_BUFFER_TOO_SMALL;}
    for (size_t i = 0; i < frames.size(); ++i) {copy_name(out[i].value, frames[i]);}
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_get_frame_history(const tf2_shm_buffer * buffer, const char * name,
  tf2_shm_frame_history * out)
{
  if (!buffer || !name || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    tf2_shm::Buffer::FrameHistory h;
    std::string parent;
    const auto status = buffer->impl->frameHistory(name, h, &parent);
    if (status == tf2_shm::Status::ok) {
      *out = {describe_frame(h.frame), stats(h.history), {}};
      copy_name(out->parent_name, parent);
    }
    return status_code(status);
  });
}

tf2_shm_status tf2_shm_frame_histories(const tf2_shm_buffer * buffer, tf2_shm_frame_history * out,
  size_t capacity, size_t * count)
{
  if (!buffer || !count || (capacity && !out)) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto frames = buffer->impl->frameHistory();
    *count = frames.size();
    if (capacity < *count) {return TF2_SHM_BUFFER_TOO_SMALL;}
    for (size_t i = 0; i < frames.size(); ++i) {
      const auto & h = frames[i];
      out[i] = {describe_frame(h.frame), stats(h.history), {}};
      if (h.frame.parent) {copy_name(out[i].parent_name, frames.at(h.frame.parent - 1).frame.name);}
    }
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_inspect_lookup(const tf2_shm_buffer * buffer, const char * target,
  const char * source, int64_t stamp, tf2_shm_inspection * out)
{
  if (!buffer || !target || !source || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto i = buffer->impl->inspectLookup(target, source, stamp);
    *out = {};
    out->status = export_result(i.result, &out->pose);
    out->unknown_target = i.unknown_target;
    out->unknown_source = i.unknown_source;
    out->requested_ns = i.requested;
    copy_name(out->child, i.child);
    copy_name(out->current_parent, i.current_parent);
    out->has_history = i.history.has_value();
    if (i.history) {out->history = stats(*i.history);}
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_writer_is_delegated(const tf2_shm_writer * writer, const char * name,
  uint8_t * out)
{
  if (!writer || !name || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    *out = writer->impl.is_delegated(name);
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_writer_graph(const tf2_shm_writer * writer, tf2_shm_graph_info * graph,
  tf2_shm_frame_info * out, size_t capacity, size_t * count)
{
  if (!writer || !graph || !count || (capacity && !out)) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto g = writer->impl.graph();
    copy_name(graph->instance_id, g.instance_id);
    graph->revision = g.revision;
    graph->abi = g.abi;
    return export_frames(g.frames, out, capacity, count);
  });
}

tf2_shm_status tf2_shm_writer_get_stats(const tf2_shm_writer * writer, tf2_shm_writer_stats * out)
{
  if (!writer || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  const auto s = writer->impl.stats();
  *out = {s.received, s.accepted, s.rejected, s.out_of_order, s.duplicates, s.invalid,
    s.registry_full, s.overwrites, s.resets, s.allocated, s.dynamic_frames, s.static_frames,
    s.reserved_rings, s.reserved_bytes, s.shm_budget_rejected};
  return TF2_SHM_OK;
}

tf2_shm_status tf2_shm_writer_frame_stats(const tf2_shm_writer * writer, uint32_t id,
  tf2_shm_frame_stats * out)
{
  if (!writer || !id || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    *out = stats(writer->impl.frame_stats(id));
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_writer_queues(const tf2_shm_writer * writer, tf2_shm_queue_info * out,
  size_t capacity, size_t * count)
{
  if (!writer || !count || (capacity && !out)) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto queues = writer->impl.queue_stats();
    *count = queues.size();
    if (capacity < *count) {return TF2_SHM_BUFFER_TOO_SMALL;}
    for (size_t i = 0; i < queues.size(); ++i) {
      copy_name(out[i].name, queues[i].name);
      out[i].stats = export_queue(queues[i]);
    }
    return TF2_SHM_OK;
  });
}

void tf2_shm_writer_stop(tf2_shm_writer * writer)
{
  if (writer) {writer->impl.stop();}
}

struct tf2_shm_queue_monitor
{
  tf2_shm::QueueMonitor impl;
};

tf2_shm_status tf2_shm_queue_monitor_open(const tf2_shm_namespace_options * options,
  uint64_t instance, const char * queue, uint32_t capacity, tf2_shm_queue_monitor ** out)
{
  if (!out) {return TF2_SHM_INVALID_ARGUMENT;}
  *out = nullptr;
  if (!queue || !tf2_shm::valid_capacity(capacity)) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    tf2_shm::NamespaceOptions space;
    configure_namespace(space, options);
    *out = new tf2_shm_queue_monitor{tf2_shm::QueueMonitor(space, instance, queue, capacity)};
    return TF2_SHM_OK;
  });
}

uint32_t tf2_shm_queue_monitor_observe(const tf2_shm_queue_monitor * monitor)
{
  return monitor ? monitor->impl.observe_publications().observed : 0;
}

tf2_shm_status tf2_shm_queue_monitor_wait(const tf2_shm_queue_monitor * monitor,
  uint32_t observed, int64_t timeout)
{
  if (!monitor || timeout < 0) {return TF2_SHM_INVALID_ARGUMENT;}
  auto watch = monitor->impl.observe_publications();
  if (watch.observed != observed) {return TF2_SHM_OK;}
  const auto until = deadline(timeout);
  while (true) {
    switch (tf2_shm::wait(watch, until)) {
      case tf2_shm::WaitStatus::changed: return TF2_SHM_OK;
      case tf2_shm::WaitStatus::interrupted: continue;
      case tf2_shm::WaitStatus::timeout: return TF2_SHM_TIMEOUT;
      default: return TF2_SHM_WAIT_ERROR;
    }
  }
}

void tf2_shm_queue_monitor_destroy(tf2_shm_queue_monitor * monitor) {delete monitor;}

int tf2_shm_futex_waitv_supported(void) {return tf2_shm::AsyncWaiter::supported();}
size_t tf2_shm_ring_size_bytes(uint32_t capacity)
{
  return tf2_shm::valid_capacity(capacity) ? tf2_shm::ring_size(capacity) : 0;
}
int64_t tf2_shm_monotonic_now_ns(void) {return tf2_shm::monotonic_now_ns();}
uint32_t tf2_shm_registry_abi_version(void) {return tf2_shm::registry_abi_version;}
