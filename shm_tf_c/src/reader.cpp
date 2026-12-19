// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "internal.hpp"

using namespace c_api;

using Timeout = shm_tf::Buffer::Timeout;

shm_tf_status shm_tf_buffer_open_with_options(
  const shm_tf_buffer_options * options, shm_tf_buffer ** out)
{
  if (!out) {return SHM_TF_INVALID_ARGUMENT;}
  *out = nullptr;
  return call_native([&] {
    shm_tf::BufferOptions native;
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
    *out = new shm_tf_buffer(std::move(native));
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_lookup_query(const shm_tf_buffer * buffer, const shm_tf_query * q,
  int64_t timeout, const shm_tf_cancellation * cancel, shm_tf_pose * out)
{
  if (!buffer || !valid(q) || !out || timeout < 0) {return SHM_TF_INVALID_ARGUMENT;}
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

shm_tf_status shm_tf_lookup_full(const shm_tf_buffer * buffer, const char * target,
  int64_t target_time, const char * source, int64_t source_time, const char * fixed,
  int64_t timeout, shm_tf_pose * out)
{
  if (!fixed) {return SHM_TF_INVALID_ARGUMENT;}
  const shm_tf_query query{target, source, source_time, fixed, target_time};
  return shm_tf_lookup_query(buffer, &query, timeout, nullptr, out);
}

shm_tf_status shm_tf_can_transform(const shm_tf_buffer * buffer,
  const shm_tf_query * query, int64_t timeout)
{
  if (!buffer || !valid(query) || timeout < 0) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    auto & b = *buffer->impl;
    return status_code(query->fixed ?
      b.transformStatus(query->target, query->target_time_ns, query->source,
        query->source_time_ns, query->fixed, Timeout(timeout)) :
      b.transformStatus(query->target, query->source, query->source_time_ns, Timeout(timeout)));
  });
}

shm_tf_status shm_tf_lookup_matrix(const shm_tf_buffer * buffer,
  const shm_tf_query * query, int64_t timeout, shm_tf_matrix * out)
{
  if (!out) {return SHM_TF_INVALID_ARGUMENT;}
  shm_tf_pose result;
  const auto status = shm_tf_lookup_query(buffer, query, timeout, nullptr, &result);
  if (status != SHM_TF_OK) {return status;}
  return shm_tf_pose_matrix(&result, out);
}

shm_tf_status shm_tf_lookup_velocity(const shm_tf_buffer * buffer, const char * tracking,
  const char * observation, const char * reference, const double point[3],
  const char * point_frame, int64_t stamp, int64_t interval, shm_tf_velocity * out)
{
  if (!buffer || !tracking || !observation || !reference || !point || !point_frame || !out) {
    return SHM_TF_INVALID_ARGUMENT;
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

static shm_tf::FrameHandle handle(shm_tf_frame_handle h) {return {h.id, h.generation};}

shm_tf_status shm_tf_get_frame_id(const shm_tf_buffer * buffer, const char * name,
  shm_tf_frame_handle * out)
{
  if (!buffer || !name || !out) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto h = buffer->impl->getFrameId(name);
    if (!h) {return SHM_TF_UNKNOWN_FRAME;}
    *out = {h.id, h.generation};
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_get_parent(const shm_tf_buffer * buffer, shm_tf_frame_handle child,
  int64_t stamp, shm_tf_frame_handle * out)
{
  if (!buffer || !out) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    const auto h = buffer->impl->getParent(handle(child), stamp);
    if (!h) {return SHM_TF_UNKNOWN_FRAME;}
    *out = {h.id, h.generation};
    return SHM_TF_OK;
  });
}

shm_tf_status shm_tf_preload(const shm_tf_buffer * buffer, shm_tf_frame_handle frame)
{
  if (!buffer) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {return status_code(buffer->impl->preload(handle(frame)));});
}

shm_tf_status shm_tf_prepare(const shm_tf_buffer * buffer, shm_tf_frame_handle target,
  shm_tf_frame_handle source)
{
  if (!buffer) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    return status_code(buffer->impl->prepare(handle(target), handle(source)));
  });
}

shm_tf_status shm_tf_lookup_handles(const shm_tf_buffer * buffer, const shm_tf_path * path,
  int64_t stamp, int64_t timeout, shm_tf_pose * out)
{
  if (!buffer || !path || timeout < 0 || !out) {return SHM_TF_INVALID_ARGUMENT;}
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

shm_tf_status shm_tf_lookup_batch(const shm_tf_buffer * buffer, const shm_tf_path * path,
  const int64_t * stamps, size_t count, const double * points, double * out, size_t * completed)
{
  if (!completed) {return SHM_TF_INVALID_ARGUMENT;}
  *completed = 0;
  if (!buffer || !path || (count && (!stamps || !out)) ||
    count > SIZE_MAX / sizeof(double) / (points ? 3 : 16))
  {
    return SHM_TF_INVALID_ARGUMENT;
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

shm_tf_status shm_tf_clear_cache(shm_tf_buffer * buffer)
{
  if (!buffer) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {buffer->impl->clearCache(); return SHM_TF_OK;});
}

const char * shm_tf_discovery_name(const shm_tf_buffer * buffer)
{
  return buffer ? buffer->impl->discoveryName().c_str() : nullptr;
}

shm_tf_status shm_tf_wait_for_graph_change(const shm_tf_buffer * buffer,
  shm_tf_graph_version since, int64_t timeout, const shm_tf_cancellation * cancel,
  shm_tf_graph_version * out)
{
  if (!buffer || !out || timeout < 0) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    shm_tf::Buffer::GraphVersion current{};
    const auto status = buffer->impl->waitForGraphChange({since.instance, since.revision},
        current, Timeout(timeout), cancel ? &cancel->impl : nullptr);
    if (status == shm_tf::Status::ok) {*out = {current.instance, current.revision};}
    return status_code(status);
  });
}

shm_tf_status shm_tf_wait_for_transform_change(const shm_tf_buffer * buffer,
  const char * target, const char * source, const shm_tf_pose * previous, int64_t timeout,
  const shm_tf_cancellation * cancel, shm_tf_pose * out)
{
  if (!buffer || !target || !source || !out || timeout < 0) {return SHM_TF_INVALID_ARGUMENT;}
  return call_native([&] {
    shm_tf::Result last;
    if (previous) {last = {shm_tf::Status::ok, native_pose(*previous), previous->timestamp_ns};}
    return export_result(buffer->impl->waitForTransformChange(target, source,
      previous ? &last : nullptr, Timeout(timeout), cancel ? &cancel->impl : nullptr), out);
  });
}
