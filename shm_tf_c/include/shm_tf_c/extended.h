/* Copyright 2026 Maik Knof
 * SPDX-License-Identifier: Apache-2.0
 *
 * Advanced lookups, graph inspection and cancellation. Included by shm_tf.h.
 * Times and timeouts are signed nanoseconds. Outputs are written on success
 * unless documented otherwise. No function takes ownership of input strings.
 */
#ifndef SHM_TF_C_EXTENDED_H_
#define SHM_TF_C_EXTENDED_H_

#include "shm_tf_c/shm_tf.h"

#ifdef __cplusplus
extern "C" {
#endif
#define SHM_TF_EXT_API __attribute__((visibility("default")))

typedef struct shm_tf_cancellation shm_tf_cancellation;
typedef struct shm_tf_request shm_tf_request;
typedef struct shm_tf_queue_monitor shm_tf_queue_monitor;

/* Zero initialization selects native defaults. Use the disable flags to opt out. */
typedef struct shm_tf_buffer_options
{
  shm_tf_namespace_options namespace_options;
  uint32_t max_retries, max_depth, recent_samples;
  uint8_t eager_mapping, prefault, disable_futex_waitv, private_cache;
  uint8_t disable_recent_samples;  /* Override the default scan length with zero. */
} shm_tf_buffer_options;

/* NULL fixed selects a single-time lookup at source_time_ns. */
typedef struct shm_tf_query
{
  const char *target, *source;
  int64_t source_time_ns;
  const char *fixed;
  int64_t target_time_ns;
} shm_tf_query;

typedef struct shm_tf_frame_handle
{
  uint32_t id;
  uint64_t generation;
} shm_tf_frame_handle;

/* A zero-initialized fixed handle selects single-time lookups. */
typedef struct shm_tf_path
{
  shm_tf_frame_handle target, source, fixed;
  int64_t target_time_ns;
} shm_tf_path;

typedef struct shm_tf_matrix
{
  int64_t timestamp_ns;
  double values[16];  /* row-major */
} shm_tf_matrix;

typedef struct shm_tf_velocity
{
  int64_t timestamp_ns;
  double linear[3], angular[3];
} shm_tf_velocity;

typedef struct shm_tf_graph_version
{
  uint64_t instance, revision;
} shm_tf_graph_version;

typedef struct shm_tf_buffer_info
{
  shm_tf_graph_version version;
  uint32_t max_frames, known_frames, static_frames, dynamic_frames;
  uint64_t registry_bytes, published_ring_bytes, reserved_shm_bytes;
} shm_tf_buffer_info;

typedef struct shm_tf_frame_name
{
  char value[256];
} shm_tf_frame_name;

typedef struct shm_tf_frame_info
{
  uint32_t id, parent;
  uint64_t version;
  char name[256], shm_name[256];
  uint32_t capacity, shm_offset;
  uint64_t shm_size;
  uint8_t is_static, has_buffer;
} shm_tf_frame_info;

typedef struct shm_tf_frame_stats
{
  uint64_t out_of_order, retained, wake_calls, woken;
  int64_t oldest_ns, newest_ns;
} shm_tf_frame_stats;

typedef struct shm_tf_frame_history
{
  shm_tf_frame_info frame;
  shm_tf_frame_stats history;
  char parent_name[256];
} shm_tf_frame_history;

typedef struct shm_tf_inspection
{
  shm_tf_status status;
  shm_tf_pose pose;
  uint8_t unknown_target, unknown_source, has_history;
  char child[256], current_parent[256];
  int64_t requested_ns;
  shm_tf_frame_stats history;
} shm_tf_inspection;

SHM_TF_EXT_API shm_tf_status shm_tf_buffer_open_with_options(
  const shm_tf_buffer_options *options, shm_tf_buffer **out);
SHM_TF_EXT_API shm_tf_status shm_tf_lookup_full(
  const shm_tf_buffer *buffer, const char *target, int64_t target_time_ns,
  const char *source, int64_t source_time_ns, const char *fixed, int64_t timeout_ns,
  shm_tf_pose *out);
SHM_TF_EXT_API shm_tf_status shm_tf_lookup_query(
  const shm_tf_buffer *buffer, const shm_tf_query *query, int64_t timeout_ns,
  const shm_tf_cancellation *cancel, shm_tf_pose *out);
/* Returns SHM_TF_OK if available, otherwise the lookup failure. */
SHM_TF_EXT_API shm_tf_status shm_tf_can_transform(
  const shm_tf_buffer *buffer, const shm_tf_query *query, int64_t timeout_ns);
SHM_TF_EXT_API shm_tf_status shm_tf_lookup_matrix(
  const shm_tf_buffer *buffer, const shm_tf_query *query, int64_t timeout_ns,
  shm_tf_matrix *out);
SHM_TF_EXT_API shm_tf_status shm_tf_lookup_velocity(
  const shm_tf_buffer *buffer, const char *tracking, const char *observation,
  const char *reference, const double point[3], const char *point_frame,
  int64_t time_ns, int64_t interval_ns, shm_tf_velocity *out);

SHM_TF_EXT_API shm_tf_status shm_tf_get_frame_id(
  const shm_tf_buffer *buffer, const char *name, shm_tf_frame_handle *out);
SHM_TF_EXT_API shm_tf_status shm_tf_get_parent(
  const shm_tf_buffer *buffer, shm_tf_frame_handle child, int64_t stamp_ns,
  shm_tf_frame_handle *out);
SHM_TF_EXT_API shm_tf_status shm_tf_preload(
  const shm_tf_buffer *buffer, shm_tf_frame_handle frame);
SHM_TF_EXT_API shm_tf_status shm_tf_prepare(
  const shm_tf_buffer *buffer, shm_tf_frame_handle target, shm_tf_frame_handle source);
SHM_TF_EXT_API shm_tf_status shm_tf_lookup_handles(
  const shm_tf_buffer *buffer, const shm_tf_path *path, int64_t stamp_ns,
  int64_t timeout_ns, shm_tf_pose *out);
/* NULL points writes count row-major matrices, otherwise count XYZ triples.
 * On failure only the first *completed outputs are valid. */
SHM_TF_EXT_API shm_tf_status shm_tf_lookup_batch(
  const shm_tf_buffer *buffer, const shm_tf_path *path, const int64_t *stamps_ns,
  size_t count, const double *points, double *out, size_t *completed);
SHM_TF_EXT_API shm_tf_status shm_tf_clear_cache(shm_tf_buffer *buffer);
/* Borrowed until buffer destruction. */
SHM_TF_EXT_API const char *shm_tf_discovery_name(const shm_tf_buffer *buffer);
/* On an ABI mismatch, optional incompatible_abi receives the observed version. */
SHM_TF_EXT_API shm_tf_status shm_tf_get_buffer_info(
  const shm_tf_buffer *buffer, shm_tf_buffer_info *out, uint32_t *incompatible_abi);
/* Array queries set *count to the required length. Pass NULL and capacity 0
 * to measure. Insufficient capacity returns SHM_TF_BUFFER_TOO_SMALL without
 * writing any array elements. A growing graph can require another attempt. */
SHM_TF_EXT_API shm_tf_status shm_tf_frame_topology(
  const shm_tf_buffer *buffer, shm_tf_frame_info *out, size_t capacity, size_t *count);
SHM_TF_EXT_API shm_tf_status shm_tf_frame_chain(
  const shm_tf_buffer *buffer, const shm_tf_query *query,
  shm_tf_frame_name *out, size_t capacity, size_t *count);
SHM_TF_EXT_API shm_tf_status shm_tf_get_frame_history(
  const shm_tf_buffer *buffer, const char *name, shm_tf_frame_history *out);
SHM_TF_EXT_API shm_tf_status shm_tf_frame_histories(
  const shm_tf_buffer *buffer, shm_tf_frame_history *out, size_t capacity, size_t *count);
/* On successful inspection, out->status is the lookup result, including failures. */
SHM_TF_EXT_API shm_tf_status shm_tf_inspect_lookup(
  const shm_tf_buffer *buffer, const char *target, const char *source,
  int64_t stamp_ns, shm_tf_inspection *out);

SHM_TF_EXT_API shm_tf_status shm_tf_wait_for_graph_change(
  const shm_tf_buffer *buffer, shm_tf_graph_version since, int64_t timeout_ns,
  const shm_tf_cancellation *cancel, shm_tf_graph_version *out);
SHM_TF_EXT_API shm_tf_status shm_tf_wait_for_transform_change(
  const shm_tf_buffer *buffer, const char *target, const char *source,
  const shm_tf_pose *previous, int64_t timeout_ns, const shm_tf_cancellation *cancel,
  shm_tf_pose *out);
/* One-shot, thread-safe token. Keep it alive until all waiters have returned. */
SHM_TF_EXT_API shm_tf_status shm_tf_cancellation_create(shm_tf_cancellation **out);
SHM_TF_EXT_API void shm_tf_cancel(shm_tf_cancellation *token);
SHM_TF_EXT_API int shm_tf_cancelled(const shm_tf_cancellation *token);
SHM_TF_EXT_API int shm_tf_cancellation_fd(const shm_tf_cancellation *token);
SHM_TF_EXT_API void shm_tf_cancellation_destroy(shm_tf_cancellation *token);

/* A request owns its query. Poll the borrowed fd for readability without
 * reading or closing it. The result remains available until destruction. */
SHM_TF_EXT_API shm_tf_status shm_tf_lookup_async(
  const shm_tf_buffer *buffer, const shm_tf_query *query, int64_t timeout_ns,
  shm_tf_request **out);
SHM_TF_EXT_API int shm_tf_request_fd(const shm_tf_request *request);
SHM_TF_EXT_API shm_tf_status shm_tf_request_result(
  const shm_tf_request *request, shm_tf_pose *out);
SHM_TF_EXT_API void shm_tf_request_cancel(shm_tf_request *request);
SHM_TF_EXT_API void shm_tf_request_destroy(shm_tf_request *request);

typedef struct shm_tf_capacity
{
  const char *child;
  uint32_t capacity;
} shm_tf_capacity;

typedef struct shm_tf_writer_config
{
  shm_tf_writer_options options;
  const shm_tf_direct_edge *edges;
  size_t edge_count;
  const shm_tf_transform_queue *queues;
  size_t queue_count;
  const shm_tf_capacity *capacities;
  size_t capacity_count;
  uint8_t preallocate_configured;
} shm_tf_writer_config;

typedef struct shm_tf_writer_stats
{
  uint64_t received, accepted, rejected, out_of_order, duplicates, invalid, registry_full,
    overwrites, resets, allocated, dynamic_frames, static_frames, reserved_rings,
    reserved_bytes, shm_budget_rejected;
} shm_tf_writer_stats;

typedef struct shm_tf_queue_info
{
  char name[256];
  shm_tf_queue_stats stats;
} shm_tf_queue_info;

typedef struct shm_tf_graph_info
{
  char instance_id[256];
  uint64_t revision;
  uint32_t abi;
} shm_tf_graph_info;

typedef struct shm_tf_insertion
{
  shm_tf_status status;
  uint8_t topology_changed;
  int64_t previous_ns;
} shm_tf_insertion;

SHM_TF_EXT_API shm_tf_status shm_tf_writer_open_configured(
  const shm_tf_writer_config *config, shm_tf_writer **out);
SHM_TF_EXT_API shm_tf_status shm_tf_writer_insert_detailed(
  shm_tf_writer *writer, const shm_tf_transform_update *updates, size_t count,
  shm_tf_insertion *results);
SHM_TF_EXT_API shm_tf_status shm_tf_writer_is_delegated(
  const shm_tf_writer *writer, const char *child, uint8_t *out);
SHM_TF_EXT_API shm_tf_status shm_tf_writer_graph(
  const shm_tf_writer *writer, shm_tf_graph_info *graph, shm_tf_frame_info *out,
  size_t capacity, size_t *count);
SHM_TF_EXT_API shm_tf_status shm_tf_writer_get_stats(
  const shm_tf_writer *writer, shm_tf_writer_stats *out);
SHM_TF_EXT_API shm_tf_status shm_tf_writer_frame_stats(
  const shm_tf_writer *writer, uint32_t id, shm_tf_frame_stats *out);
SHM_TF_EXT_API shm_tf_status shm_tf_writer_queues(
  const shm_tf_writer *writer, shm_tf_queue_info *out, size_t capacity, size_t *count);
SHM_TF_EXT_API void shm_tf_writer_stop(shm_tf_writer *writer);

SHM_TF_EXT_API shm_tf_status shm_tf_queue_monitor_open(
  const shm_tf_namespace_options *options, uint64_t instance, const char *queue,
  uint32_t capacity, shm_tf_queue_monitor **out);
SHM_TF_EXT_API uint32_t shm_tf_queue_monitor_observe(const shm_tf_queue_monitor *monitor);
SHM_TF_EXT_API shm_tf_status shm_tf_queue_monitor_wait(
  const shm_tf_queue_monitor *monitor, uint32_t observed, int64_t timeout_ns);
SHM_TF_EXT_API void shm_tf_queue_monitor_destroy(shm_tf_queue_monitor *monitor);

SHM_TF_EXT_API int shm_tf_futex_waitv_supported(void);
SHM_TF_EXT_API size_t shm_tf_ring_size_bytes(uint32_t capacity);
SHM_TF_EXT_API int64_t shm_tf_monotonic_now_ns(void);
SHM_TF_EXT_API uint32_t shm_tf_registry_abi_version(void);
SHM_TF_EXT_API shm_tf_status shm_tf_pose_normalize(shm_tf_pose *pose);
SHM_TF_EXT_API shm_tf_status shm_tf_pose_inverse(const shm_tf_pose *pose, shm_tf_pose *out);
SHM_TF_EXT_API shm_tf_status shm_tf_pose_compose(
  const shm_tf_pose *lhs, const shm_tf_pose *rhs, shm_tf_pose *out);
SHM_TF_EXT_API shm_tf_status shm_tf_pose_interpolate(
  const shm_tf_pose *first, const shm_tf_pose *second, double fraction, shm_tf_pose *out);
SHM_TF_EXT_API shm_tf_status shm_tf_pose_apply(
  const shm_tf_pose *pose, const double point[3], double out[3]);
SHM_TF_EXT_API shm_tf_status shm_tf_pose_matrix(
  const shm_tf_pose *pose, shm_tf_matrix *out);

#undef SHM_TF_EXT_API
#ifdef __cplusplus
}
#endif
#endif
