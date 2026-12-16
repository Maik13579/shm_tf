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

shm_tf_frame_info describe_frame(const shm_tf::FrameInfo & f)
{
  shm_tf_frame_info result{f.id, f.parent, f.version, {}, {}, f.capacity, f.shm_offset,
    f.shm_size, f.is_static, f.has_buffer};
  copy_name(result.name, f.name);
  copy_name(result.shm_name, f.shm_name);
  return result;
}

shm_tf_frame_stats stats(const shm_tf::FrameStats & s)
{
  return {s.out_of_order, s.retained, s.wake_calls, s.woken, s.oldest, s.newest};
}

shm_tf_status export_frames(const std::vector<shm_tf::FrameInfo> & frames,
  shm_tf_frame_info * out, size_t capacity, size_t * count)
{
  *count = frames.size();
  if (capacity < *count) {return SHM_TF_BUFFER_TOO_SMALL;}
  std::transform(frames.begin(), frames.end(), out, describe_frame);
  return SHM_TF_OK;
}
}  // namespace

shm_tf_status shm_tf_get_buffer_info(const shm_tf_buffer * buffer, shm_tf_buffer_info * out,
  uint32_t * incompatible_abi)
{
  if (!buffer || !out) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    shm_tf::Buffer::BufferInfo info;
    std::optional<uint32_t> abi;
    const auto status = buffer->impl->bufferInfo(info, &abi);
    if (incompatible_abi) {*incompatible_abi = abi.value_or(0);}
    if (status == shm_tf::Status::ok) {
      *out = {{info.instance, info.revision}, info.max_frames, info.known_frames,
        info.static_frames, info.dynamic_frames, info.registry_bytes,
        info.published_ring_bytes, info.reserved_shm_bytes};
    }
    return status_code(status);
  });
}

shm_tf_status shm_tf_frame_topology(const shm_tf_buffer * buffer, shm_tf_frame_info * out,
  size_t capacity, size_t * count)
{
  if (!buffer || !count || (capacity && !out)) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    std::vector<shm_tf::FrameInfo> frames;
    const auto status = buffer->impl->frameTopology(frames);
    if (status != shm_tf::Status::ok) {return status_code(status);}
    return export_frames(frames, out, capacity, count);
  });
}

shm_tf_status shm_tf_frame_chain(const shm_tf_buffer * buffer, const shm_tf_query * q,
  shm_tf_frame_name * out, size_t capacity, size_t * count)
{
  if (!buffer || !valid(q) || !count || (capacity && !out)) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&]() -> shm_tf_status {
    std::vector<std::string> frames;
    const auto status = buffer->impl->frameChain(q->target,
        q->fixed ? q->target_time_ns : q->source_time_ns, q->source, q->source_time_ns,
        q->fixed ? q->fixed : q->target, frames);
    if (status != shm_tf::Status::ok) {return status_code(status);}
    *count = frames.size();
    if (capacity < *count) {return SHM_TF_BUFFER_TOO_SMALL;}
    for (size_t i = 0; i < frames.size(); ++i) {copy_name(out[i].value, frames[i]);}
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_get_frame_history(const shm_tf_buffer * buffer, const char * name,
  shm_tf_frame_history * out)
{
  if (!buffer || !name || !out) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    shm_tf::Buffer::FrameHistory h;
    std::string parent;
    const auto status = buffer->impl->frameHistory(name, h, &parent);
    if (status == shm_tf::Status::ok) {
      *out = {describe_frame(h.frame), stats(h.history), {}};
      copy_name(out->parent_name, parent);
    }
    return status_code(status);
  });
}

shm_tf_status shm_tf_frame_histories(const shm_tf_buffer * buffer, shm_tf_frame_history * out,
  size_t capacity, size_t * count)
{
  if (!buffer || !count || (capacity && !out)) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto frames = buffer->impl->frameHistory();
    *count = frames.size();
    if (capacity < *count) {return SHM_TF_BUFFER_TOO_SMALL;}
    for (size_t i = 0; i < frames.size(); ++i) {
      const auto & h = frames[i];
      out[i] = {describe_frame(h.frame), stats(h.history), {}};
      if (h.frame.parent) {copy_name(out[i].parent_name, frames.at(h.frame.parent - 1).frame.name);}
    }
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_inspect_lookup(const shm_tf_buffer * buffer, const char * target,
  const char * source, int64_t stamp, shm_tf_inspection * out)
{
  if (!buffer || !target || !source || !out) {return SHM_TF_INVALID_ARGUMENT;}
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
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_writer_is_delegated(const shm_tf_writer * writer, const char * name,
  uint8_t * out)
{
  if (!writer || !name || !out) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    *out = writer->impl.is_delegated(name);
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_writer_graph(const shm_tf_writer * writer, shm_tf_graph_info * graph,
  shm_tf_frame_info * out, size_t capacity, size_t * count)
{
  if (!writer || !graph || !count || (capacity && !out)) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto g = writer->impl.graph();
    copy_name(graph->instance_id, g.instance_id);
    graph->revision = g.revision;
    graph->abi = g.abi;
    return export_frames(g.frames, out, capacity, count);
  });
}

shm_tf_status shm_tf_writer_get_stats(const shm_tf_writer * writer, shm_tf_writer_stats * out)
{
  if (!writer || !out) {return SHM_TF_INVALID_ARGUMENT;}
  const auto s = writer->impl.stats();
  *out = {s.received, s.accepted, s.rejected, s.out_of_order, s.duplicates, s.invalid,
    s.registry_full, s.overwrites, s.resets, s.allocated, s.dynamic_frames, s.static_frames,
    s.reserved_rings, s.reserved_bytes, s.shm_budget_rejected};
  return SHM_TF_OK;
}

shm_tf_status shm_tf_writer_frame_stats(const shm_tf_writer * writer, uint32_t id,
  shm_tf_frame_stats * out)
{
  if (!writer || !id || !out) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    *out = stats(writer->impl.frame_stats(id));
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_writer_queues(const shm_tf_writer * writer, shm_tf_queue_info * out,
  size_t capacity, size_t * count)
{
  if (!writer || !count || (capacity && !out)) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto queues = writer->impl.queue_stats();
    *count = queues.size();
    if (capacity < *count) {return SHM_TF_BUFFER_TOO_SMALL;}
    for (size_t i = 0; i < queues.size(); ++i) {
      copy_name(out[i].name, queues[i].name);
      out[i].stats = export_queue(queues[i]);
    }
    return SHM_TF_OK;
  });
}

void shm_tf_writer_stop(shm_tf_writer * writer)
{
  if (writer) {writer->impl.stop();}
}

struct shm_tf_queue_monitor
{
  shm_tf::QueueMonitor impl;
};

shm_tf_status shm_tf_queue_monitor_open(const shm_tf_namespace_options * options,
  uint64_t instance, const char * queue, uint32_t capacity, shm_tf_queue_monitor ** out)
{
  if (!out) {return SHM_TF_INVALID_ARGUMENT;}
  *out = nullptr;
  if (!queue || !shm_tf::valid_capacity(capacity)) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    shm_tf::NamespaceOptions space;
    configure_namespace(space, options);
    *out = new shm_tf_queue_monitor{shm_tf::QueueMonitor(space, instance, queue, capacity)};
    return SHM_TF_OK;
  });
}

uint32_t shm_tf_queue_monitor_observe(const shm_tf_queue_monitor * monitor)
{
  return monitor ? monitor->impl.observe_publications().observed : 0;
}

shm_tf_status shm_tf_queue_monitor_wait(const shm_tf_queue_monitor * monitor,
  uint32_t observed, int64_t timeout)
{
  if (!monitor || timeout < 0) {return SHM_TF_INVALID_ARGUMENT;}
  auto watch = monitor->impl.observe_publications();
  if (watch.observed != observed) {return SHM_TF_OK;}
  const auto until = deadline(timeout);
  while (true) {
    switch (shm_tf::wait(watch, until)) {
      case shm_tf::WaitStatus::changed: return SHM_TF_OK;
      case shm_tf::WaitStatus::interrupted: continue;
      case shm_tf::WaitStatus::timeout: return SHM_TF_TIMEOUT;
      default: return SHM_TF_WAIT_ERROR;
    }
  }
}

void shm_tf_queue_monitor_destroy(shm_tf_queue_monitor * monitor) {delete monitor;}

int shm_tf_futex_waitv_supported(void) {return shm_tf::AsyncWaiter::supported();}
size_t shm_tf_ring_size_bytes(uint32_t capacity)
{
  return shm_tf::valid_capacity(capacity) ? shm_tf::ring_size(capacity) : 0;
}
int64_t shm_tf_monotonic_now_ns(void) {return shm_tf::monotonic_now_ns();}
uint32_t shm_tf_registry_abi_version(void) {return shm_tf::registry_abi_version;}
