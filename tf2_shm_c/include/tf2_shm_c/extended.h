/* Copyright 2026 Maik Knof
 * SPDX-License-Identifier: Apache-2.0
 *
 * Advanced lookups, graph inspection and cancellation. Included by tf2_shm.h.
 * Times and timeouts are signed nanoseconds. Outputs are written on success
 * unless documented otherwise. No function takes ownership of input strings.
 */
#ifndef TF2_SHM_C_EXTENDED_H_
#define TF2_SHM_C_EXTENDED_H_

#include "tf2_shm_c/tf2_shm.h"

#ifdef __cplusplus
extern "C" {
#endif
#define TF2_SHM_EXT_API __attribute__((visibility("default")))

typedef struct tf2_shm_cancellation tf2_shm_cancellation;
typedef struct tf2_shm_request tf2_shm_request;
typedef struct tf2_shm_queue_monitor tf2_shm_queue_monitor;

/* Zero initialization selects native defaults. Use the disable flags to opt out. */
typedef struct tf2_shm_buffer_options
{
  tf2_shm_namespace_options namespace_options;
  uint32_t max_retries, max_depth, recent_samples;
  uint8_t eager_mapping, prefault, disable_futex_waitv, private_cache;
  uint8_t disable_recent_samples;  /* Override the default scan length with zero. */
} tf2_shm_buffer_options;

/* NULL fixed selects a single-time lookup at source_time_ns. */
typedef struct tf2_shm_query
{
  const char *target, *source;
  int64_t source_time_ns;
  const char *fixed;
  int64_t target_time_ns;
} tf2_shm_query;

typedef struct tf2_shm_frame_handle
{
  uint32_t id;
  uint64_t generation;
} tf2_shm_frame_handle;

/* A zero-initialized fixed handle selects single-time lookups. */
typedef struct tf2_shm_path
{
  tf2_shm_frame_handle target, source, fixed;
  int64_t target_time_ns;
} tf2_shm_path;

typedef struct tf2_shm_matrix
{
  int64_t timestamp_ns;
  double values[16];  /* row-major */
} tf2_shm_matrix;

typedef struct tf2_shm_velocity
{
  int64_t timestamp_ns;
  double linear[3], angular[3];
} tf2_shm_velocity;

typedef struct tf2_shm_graph_version
{
  uint64_t instance, revision;
} tf2_shm_graph_version;

typedef struct tf2_shm_buffer_info
{
  tf2_shm_graph_version version;
  uint32_t max_frames, known_frames, static_frames, dynamic_frames;
  uint64_t registry_bytes, published_ring_bytes, reserved_shm_bytes;
} tf2_shm_buffer_info;

typedef struct tf2_shm_frame_name
{
  char value[256];
} tf2_shm_frame_name;

typedef struct tf2_shm_frame_info
{
  uint32_t id, parent;
  uint64_t version;
  char name[256], shm_name[256];
  uint32_t capacity, shm_offset;
  uint64_t shm_size;
  uint8_t is_static, has_buffer;
} tf2_shm_frame_info;

typedef struct tf2_shm_frame_stats
{
  uint64_t out_of_order, retained, wake_calls, woken;
  int64_t oldest_ns, newest_ns;
} tf2_shm_frame_stats;

typedef struct tf2_shm_frame_history
{
  tf2_shm_frame_info frame;
  tf2_shm_frame_stats history;
  char parent_name[256];
} tf2_shm_frame_history;

typedef struct tf2_shm_inspection
{
  tf2_shm_status status;
  tf2_shm_pose pose;
  uint8_t unknown_target, unknown_source, has_history;
  char child[256], current_parent[256];
  int64_t requested_ns;
  tf2_shm_frame_stats history;
} tf2_shm_inspection;

TF2_SHM_EXT_API tf2_shm_status tf2_shm_buffer_open_with_options(
  const tf2_shm_buffer_options *options, tf2_shm_buffer **out);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_lookup_full(
  const tf2_shm_buffer *buffer, const char *target, int64_t target_time_ns,
  const char *source, int64_t source_time_ns, const char *fixed, int64_t timeout_ns,
  tf2_shm_pose *out);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_lookup_query(
  const tf2_shm_buffer *buffer, const tf2_shm_query *query, int64_t timeout_ns,
  const tf2_shm_cancellation *cancel, tf2_shm_pose *out);
/* Returns TF2_SHM_OK if available, otherwise the lookup failure. */
TF2_SHM_EXT_API tf2_shm_status tf2_shm_can_transform(
  const tf2_shm_buffer *buffer, const tf2_shm_query *query, int64_t timeout_ns);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_lookup_matrix(
  const tf2_shm_buffer *buffer, const tf2_shm_query *query, int64_t timeout_ns,
  tf2_shm_matrix *out);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_lookup_velocity(
  const tf2_shm_buffer *buffer, const char *tracking, const char *observation,
  const char *reference, const double point[3], const char *point_frame,
  int64_t time_ns, int64_t interval_ns, tf2_shm_velocity *out);

TF2_SHM_EXT_API tf2_shm_status tf2_shm_get_frame_id(
  const tf2_shm_buffer *buffer, const char *name, tf2_shm_frame_handle *out);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_get_parent(
  const tf2_shm_buffer *buffer, tf2_shm_frame_handle child, int64_t stamp_ns,
  tf2_shm_frame_handle *out);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_preload(
  const tf2_shm_buffer *buffer, tf2_shm_frame_handle frame);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_prepare(
  const tf2_shm_buffer *buffer, tf2_shm_frame_handle target, tf2_shm_frame_handle source);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_lookup_handles(
  const tf2_shm_buffer *buffer, const tf2_shm_path *path, int64_t stamp_ns,
  int64_t timeout_ns, tf2_shm_pose *out);
/* NULL points writes count row-major matrices, otherwise count XYZ triples.
 * On failure only the first *completed outputs are valid. */
TF2_SHM_EXT_API tf2_shm_status tf2_shm_lookup_batch(
  const tf2_shm_buffer *buffer, const tf2_shm_path *path, const int64_t *stamps_ns,
  size_t count, const double *points, double *out, size_t *completed);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_clear_cache(tf2_shm_buffer *buffer);
/* Borrowed until buffer destruction. */
TF2_SHM_EXT_API const char *tf2_shm_discovery_name(const tf2_shm_buffer *buffer);
/* On an ABI mismatch, optional incompatible_abi receives the observed version. */
TF2_SHM_EXT_API tf2_shm_status tf2_shm_get_buffer_info(
  const tf2_shm_buffer *buffer, tf2_shm_buffer_info *out, uint32_t *incompatible_abi);
/* Array queries set *count to the required length. Pass NULL and capacity 0
 * to measure. Insufficient capacity returns TF2_SHM_BUFFER_TOO_SMALL without
 * writing any array elements. A growing graph can require another attempt. */
TF2_SHM_EXT_API tf2_shm_status tf2_shm_frame_topology(
  const tf2_shm_buffer *buffer, tf2_shm_frame_info *out, size_t capacity, size_t *count);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_frame_chain(
  const tf2_shm_buffer *buffer, const tf2_shm_query *query,
  tf2_shm_frame_name *out, size_t capacity, size_t *count);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_get_frame_history(
  const tf2_shm_buffer *buffer, const char *name, tf2_shm_frame_history *out);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_frame_histories(
  const tf2_shm_buffer *buffer, tf2_shm_frame_history *out, size_t capacity, size_t *count);
/* On successful inspection, out->status is the lookup result, including failures. */
TF2_SHM_EXT_API tf2_shm_status tf2_shm_inspect_lookup(
  const tf2_shm_buffer *buffer, const char *target, const char *source,
  int64_t stamp_ns, tf2_shm_inspection *out);

TF2_SHM_EXT_API tf2_shm_status tf2_shm_wait_for_graph_change(
  const tf2_shm_buffer *buffer, tf2_shm_graph_version since, int64_t timeout_ns,
  const tf2_shm_cancellation *cancel, tf2_shm_graph_version *out);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_wait_for_transform_change(
  const tf2_shm_buffer *buffer, const char *target, const char *source,
  const tf2_shm_pose *previous, int64_t timeout_ns, const tf2_shm_cancellation *cancel,
  tf2_shm_pose *out);
/* One-shot, thread-safe token. Keep it alive until all waiters have returned. */
TF2_SHM_EXT_API tf2_shm_status tf2_shm_cancellation_create(tf2_shm_cancellation **out);
TF2_SHM_EXT_API void tf2_shm_cancel(tf2_shm_cancellation *token);
TF2_SHM_EXT_API int tf2_shm_cancelled(const tf2_shm_cancellation *token);
TF2_SHM_EXT_API int tf2_shm_cancellation_fd(const tf2_shm_cancellation *token);
TF2_SHM_EXT_API void tf2_shm_cancellation_destroy(tf2_shm_cancellation *token);

/* A request owns its query. Poll the borrowed fd for readability without
 * reading or closing it. The result remains available until destruction. */
TF2_SHM_EXT_API tf2_shm_status tf2_shm_lookup_async(
  const tf2_shm_buffer *buffer, const tf2_shm_query *query, int64_t timeout_ns,
  tf2_shm_request **out);
TF2_SHM_EXT_API int tf2_shm_request_fd(const tf2_shm_request *request);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_request_result(
  const tf2_shm_request *request, tf2_shm_pose *out);
TF2_SHM_EXT_API void tf2_shm_request_cancel(tf2_shm_request *request);
TF2_SHM_EXT_API void tf2_shm_request_destroy(tf2_shm_request *request);

typedef struct tf2_shm_capacity
{
  const char *child;
  uint32_t capacity;
} tf2_shm_capacity;

typedef struct tf2_shm_writer_config
{
  tf2_shm_writer_options options;
  const tf2_shm_direct_edge *edges;
  size_t edge_count;
  const tf2_shm_transform_queue *queues;
  size_t queue_count;
  const tf2_shm_capacity *capacities;
  size_t capacity_count;
  uint8_t preallocate_configured;
} tf2_shm_writer_config;

typedef struct tf2_shm_writer_stats
{
  uint64_t received, accepted, rejected, out_of_order, duplicates, invalid, registry_full,
    overwrites, resets, allocated, dynamic_frames, static_frames, reserved_rings,
    reserved_bytes, shm_budget_rejected;
} tf2_shm_writer_stats;

typedef struct tf2_shm_queue_info
{
  char name[256];
  tf2_shm_queue_stats stats;
} tf2_shm_queue_info;

typedef struct tf2_shm_graph_info
{
  char instance_id[256];
  uint64_t revision;
  uint32_t abi;
} tf2_shm_graph_info;

typedef struct tf2_shm_insertion
{
  tf2_shm_status status;
  uint8_t topology_changed;
  int64_t previous_ns;
} tf2_shm_insertion;

TF2_SHM_EXT_API tf2_shm_status tf2_shm_writer_open_configured(
  const tf2_shm_writer_config *config, tf2_shm_writer **out);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_writer_insert_detailed(
  tf2_shm_writer *writer, const tf2_shm_transform_update *updates, size_t count,
  tf2_shm_insertion *results);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_writer_is_delegated(
  const tf2_shm_writer *writer, const char *child, uint8_t *out);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_writer_graph(
  const tf2_shm_writer *writer, tf2_shm_graph_info *graph, tf2_shm_frame_info *out,
  size_t capacity, size_t *count);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_writer_get_stats(
  const tf2_shm_writer *writer, tf2_shm_writer_stats *out);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_writer_frame_stats(
  const tf2_shm_writer *writer, uint32_t id, tf2_shm_frame_stats *out);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_writer_queues(
  const tf2_shm_writer *writer, tf2_shm_queue_info *out, size_t capacity, size_t *count);
TF2_SHM_EXT_API void tf2_shm_writer_stop(tf2_shm_writer *writer);

TF2_SHM_EXT_API tf2_shm_status tf2_shm_queue_monitor_open(
  const tf2_shm_namespace_options *options, uint64_t instance, const char *queue,
  uint32_t capacity, tf2_shm_queue_monitor **out);
TF2_SHM_EXT_API uint32_t tf2_shm_queue_monitor_observe(const tf2_shm_queue_monitor *monitor);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_queue_monitor_wait(
  const tf2_shm_queue_monitor *monitor, uint32_t observed, int64_t timeout_ns);
TF2_SHM_EXT_API void tf2_shm_queue_monitor_destroy(tf2_shm_queue_monitor *monitor);

TF2_SHM_EXT_API int tf2_shm_futex_waitv_supported(void);
TF2_SHM_EXT_API size_t tf2_shm_ring_size_bytes(uint32_t capacity);
TF2_SHM_EXT_API int64_t tf2_shm_monotonic_now_ns(void);
TF2_SHM_EXT_API uint32_t tf2_shm_registry_abi_version(void);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_pose_normalize(tf2_shm_pose *pose);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_pose_inverse(const tf2_shm_pose *pose, tf2_shm_pose *out);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_pose_compose(
  const tf2_shm_pose *lhs, const tf2_shm_pose *rhs, tf2_shm_pose *out);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_pose_interpolate(
  const tf2_shm_pose *first, const tf2_shm_pose *second, double fraction, tf2_shm_pose *out);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_pose_apply(
  const tf2_shm_pose *pose, const double point[3], double out[3]);
TF2_SHM_EXT_API tf2_shm_status tf2_shm_pose_matrix(
  const tf2_shm_pose *pose, tf2_shm_matrix *out);

#undef TF2_SHM_EXT_API
#ifdef __cplusplus
}
#endif
#endif
