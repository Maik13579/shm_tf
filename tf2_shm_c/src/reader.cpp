// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "internal.hpp"

using namespace c_api;

using Timeout = tf2_shm::Buffer::Timeout;

tf2_shm_status tf2_shm_buffer_open_with_options(
  const tf2_shm_buffer_options * options, tf2_shm_buffer ** out)
{
  if (!out) {return TF2_SHM_INVALID_ARGUMENT;}
  *out = nullptr;
  return call_native([&] {
    tf2_shm::BufferOptions native;
    if (options) {
      configure_namespace(native, &options->namespace_options);
      native.eager_mapping = options->eager_mapping;
      native.prefault = options->prefault;
      native.use_futex_waitv = !options->disable_futex_waitv;
      native.use_shared_backend = !options->private_cache;
      if (options->max_retries) {native.max_retries = options->max_retries;}
      if (options->max_depth) {native.max_depth = options->max_depth;}
      if (options->disable_recent_samples) {native.recent_samples = 0;}
      else if (options->recent_samples) {native.recent_samples = options->recent_samples;}
    }
    *out = new tf2_shm_buffer(std::move(native));
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_lookup_query(const tf2_shm_buffer * buffer, const tf2_shm_query * q,
  int64_t timeout, const tf2_shm_cancellation * cancel, tf2_shm_pose * out)
{
  if (!buffer || !valid(q) || !out || timeout < 0) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto * token = cancel ? &cancel->impl : nullptr;
    auto & b = *buffer->impl;
    const auto result = q->fixed ?
      b.lookupTransform(q->target, q->target_time_ns, q->source, q->source_time_ns,
      q->fixed, Timeout(timeout), token) :
      b.lookupTransform(q->target, q->source, q->source_time_ns, Timeout(timeout), token);
    return export_result(result, out);
  });
}

tf2_shm_status tf2_shm_lookup_full(const tf2_shm_buffer * buffer, const char * target,
  int64_t target_time, const char * source, int64_t source_time, const char * fixed,
  int64_t timeout, tf2_shm_pose * out)
{
  if (!fixed) {return TF2_SHM_INVALID_ARGUMENT;}
  const tf2_shm_query query{target, source, source_time, fixed, target_time};
  return tf2_shm_lookup_query(buffer, &query, timeout, nullptr, out);
}

tf2_shm_status tf2_shm_can_transform(const tf2_shm_buffer * buffer,
  const tf2_shm_query * query, int64_t timeout)
{
  tf2_shm_pose result;
  return tf2_shm_lookup_query(buffer, query, timeout, nullptr, &result);
}

tf2_shm_status tf2_shm_lookup_matrix(const tf2_shm_buffer * buffer,
  const tf2_shm_query * query, int64_t timeout, tf2_shm_matrix * out)
{
  if (!out) {return TF2_SHM_INVALID_ARGUMENT;}
  tf2_shm_pose result;
  const auto status = tf2_shm_lookup_query(buffer, query, timeout, nullptr, &result);
  if (status != TF2_SHM_OK) {return status;}
  return tf2_shm_pose_matrix(&result, out);
}

tf2_shm_status tf2_shm_lookup_velocity(const tf2_shm_buffer * buffer, const char * tracking,
  const char * observation, const char * reference, const double point[3],
  const char * point_frame, int64_t stamp, int64_t interval, tf2_shm_velocity * out)
{
  if (!buffer || !tracking || !observation || !reference || !point || !point_frame || !out) {
    return TF2_SHM_INVALID_ARGUMENT;
  }
  return call_native([&] {
    const auto v = buffer->impl->lookupVelocity(tracking, observation, reference,
        Eigen::Map<const Eigen::Vector3d>(point), point_frame, stamp, Timeout(interval));
    if (v) {
      *out = {v.timestamp, {v.linear.x(), v.linear.y(), v.linear.z()},
        {v.angular.x(), v.angular.y(), v.angular.z()}};
    }
    return status_code(v.status);
  });
}

static tf2_shm::FrameHandle handle(tf2_shm_frame_handle h) {return {h.id, h.generation};}

tf2_shm_status tf2_shm_get_frame_id(const tf2_shm_buffer * buffer, const char * name,
  tf2_shm_frame_handle * out)
{
  if (!buffer || !name || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto h = buffer->impl->getFrameId(name);
    if (!h) {return TF2_SHM_UNKNOWN_FRAME;}
    *out = {h.id, h.generation};
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_get_parent(const tf2_shm_buffer * buffer, tf2_shm_frame_handle child,
  int64_t stamp, tf2_shm_frame_handle * out)
{
  if (!buffer || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto h = buffer->impl->getParent(handle(child), stamp);
    if (!h) {return TF2_SHM_UNKNOWN_FRAME;}
    *out = {h.id, h.generation};
    return TF2_SHM_OK;
  });
}

tf2_shm_status tf2_shm_preload(const tf2_shm_buffer * buffer, tf2_shm_frame_handle frame)
{
  if (!buffer) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {return status_code(buffer->impl->preload(handle(frame)));});
}

tf2_shm_status tf2_shm_prepare(const tf2_shm_buffer * buffer, tf2_shm_frame_handle target,
  tf2_shm_frame_handle source)
{
  if (!buffer) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    return status_code(buffer->impl->prepare(handle(target), handle(source)));
  });
}

tf2_shm_status tf2_shm_lookup_handles(const tf2_shm_buffer * buffer, const tf2_shm_path * path,
  int64_t stamp, int64_t timeout, tf2_shm_pose * out)
{
  if (!buffer || !path || timeout < 0 || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    auto & b = *buffer->impl;
    const auto target = handle(path->target);
    const auto source = handle(path->source);
    return export_result(path->fixed.id ?
      b.lookupTransform(target, path->target_time_ns, source, stamp,
      handle(path->fixed), Timeout(timeout)) :
      b.lookupTransform(target, source, stamp, Timeout(timeout)), out);
  });
}

tf2_shm_status tf2_shm_lookup_batch(const tf2_shm_buffer * buffer, const tf2_shm_path * path,
  const int64_t * stamps, size_t count, const double * points, double * out, size_t * completed)
{
  if (!completed) {return TF2_SHM_INVALID_ARGUMENT;}
  *completed = 0;
  if (!buffer || !path || (count && (!stamps || !out)) ||
    count > SIZE_MAX / sizeof(double) / (points ? 3 : 16))
  {
    return TF2_SHM_INVALID_ARGUMENT;
  }
  return call_native([&] {
    auto & b = *buffer->impl;
    const auto target = handle(path->target);
    const auto source = handle(path->source);
    const auto result = path->fixed.id ?
      b.batch(target, path->target_time_ns, source, handle(path->fixed), stamps, count, out, points) :
      b.batch(target, source, stamps, count, out, points);
    *completed = result.completed;
    return status_code(result.status);
  });
}

tf2_shm_status tf2_shm_clear_cache(tf2_shm_buffer * buffer)
{
  if (!buffer) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {buffer->impl->clearCache(); return TF2_SHM_OK;});
}

const char * tf2_shm_discovery_name(const tf2_shm_buffer * buffer)
{
  return buffer ? buffer->impl->discoveryName().c_str() : nullptr;
}

tf2_shm_status tf2_shm_wait_for_graph_change(const tf2_shm_buffer * buffer,
  tf2_shm_graph_version since, int64_t timeout, const tf2_shm_cancellation * cancel,
  tf2_shm_graph_version * out)
{
  if (!buffer || !out || timeout < 0) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    tf2_shm::Buffer::GraphVersion current{};
    const auto status = buffer->impl->waitForGraphChange({since.instance, since.revision},
        current, Timeout(timeout), cancel ? &cancel->impl : nullptr);
    if (status == tf2_shm::Status::ok) {*out = {current.instance, current.revision};}
    return status_code(status);
  });
}

tf2_shm_status tf2_shm_wait_for_transform_change(const tf2_shm_buffer * buffer,
  const char * target, const char * source, const tf2_shm_pose * previous, int64_t timeout,
  const tf2_shm_cancellation * cancel, tf2_shm_pose * out)
{
  if (!buffer || !target || !source || !out || timeout < 0) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    tf2_shm::Result last;
    if (previous) {last = {tf2_shm::Status::ok, native_pose(*previous), previous->timestamp_ns};}
    return export_result(buffer->impl->waitForTransformChange(target, source,
      previous ? &last : nullptr, Timeout(timeout), cancel ? &cancel->impl : nullptr), out);
  });
}
