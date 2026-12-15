/* Copyright 2026 Maik Knof
 * SPDX-License-Identifier: Apache-2.0
 * Maintainer: Maik Knof
 */

/** @file
 *  @brief Read and publish shared-memory transforms from C on Linux.
 */
#ifndef TF2_SHM_C_TF2_SHM_H_
#define TF2_SHM_C_TF2_SHM_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TF2_SHM_C_API __attribute__((visibility("default")))

typedef struct tf2_shm_buffer tf2_shm_buffer;
typedef struct tf2_shm_writer tf2_shm_writer;
typedef struct tf2_shm_ring_writer tf2_shm_ring_writer;
typedef struct tf2_shm_transform_writer tf2_shm_transform_writer;

/** Fixed-width status type for callers and foreign-function interfaces. */
typedef int32_t tf2_shm_status;
enum
{
  TF2_SHM_OK = 0,
  TF2_SHM_UNKNOWN_FRAME = 1,
  TF2_SHM_DISCONNECTED = 2,
  TF2_SHM_PAST = 3,
  TF2_SHM_FUTURE = 4,
  TF2_SHM_EMPTY = 5,
  TF2_SHM_BUSY = 6,
  TF2_SHM_CYCLE = 7,
  TF2_SHM_LISTENER_UNAVAILABLE = 8,
  TF2_SHM_MAPPING_ERROR = 9,
  TF2_SHM_STALE_HANDLE = 10,
  TF2_SHM_STOPPED = 11,
  TF2_SHM_TIMEOUT = 12,
  TF2_SHM_INVALID_ARGUMENT = 13,
  TF2_SHM_WAIT_ERROR = 14,
  TF2_SHM_CANCELLED = 15,
  TF2_SHM_OLDER = 16,
  TF2_SHM_DUPLICATE = 17,
  TF2_SHM_CONFLICT = 18,
  TF2_SHM_EXHAUSTED = 19,
  TF2_SHM_REGISTRY_FULL = 20,
  TF2_SHM_SHM_BUDGET_EXCEEDED = 21,
  TF2_SHM_NAMESPACE_IN_USE = 22,
  TF2_SHM_NO_MEMORY = 23,
  TF2_SHM_SYSTEM_ERROR = 24,
  TF2_SHM_INTERNAL_ERROR = 25,
  TF2_SHM_DELEGATED = 26,
  TF2_SHM_QUEUE_FULL = 27,
  TF2_SHM_BUFFER_TOO_SMALL = 28,
  TF2_SHM_PENDING = 29
};

/** Zero-initialize options to use defaults. Strings are copied during open. */
typedef struct tf2_shm_namespace_options
{
  const char *shm_namespace;  /**< NULL uses "default". */
  const char *shm_prefix;      /**< NULL uses "tf2_shm". */
  uint64_t domain_id;
  uint8_t use_domain_id;      /**< Zero uses ROS_DOMAIN_ID, or 0 if unset. */
} tf2_shm_namespace_options;

typedef struct tf2_shm_writer_options
{
  tf2_shm_namespace_options namespace_options;
  uint32_t max_frames;        /**< Zero uses the native default. */
  uint32_t default_capacity;  /**< Zero uses the native default. */
  uint32_t liveness_lease_ms; /**< Zero uses the native default. */
  uint64_t max_shm_bytes;     /**< Zero means unlimited. */
} tf2_shm_writer_options;

typedef struct tf2_shm_direct_edge
{
  const char *parent;
  const char *child;
  uint32_t capacity;  /**< Zero uses the default capacity. */
} tf2_shm_direct_edge;

/** Target-from-source pose, with translation in meters and an XYZW quaternion. */
typedef struct tf2_shm_pose
{
  int64_t timestamp_ns;
  double translation[3];
  double quaternion_xyzw[4];
} tf2_shm_pose;

/** One parent-from-child update in a writer batch. */
typedef struct tf2_shm_transform_update
{
  const char *parent;
  const char *child;
  tf2_shm_pose pose;
  uint8_t is_static;
} tf2_shm_transform_update;

/** Return a static string. The caller does not free it. */
TF2_SHM_C_API const char *tf2_shm_status_string(tf2_shm_status status);

/** Create a read-only client, even before a writer starts. NULL options use defaults.
 *  On failure, *out is NULL. Pass an output slot that does not own a live handle.
 */
TF2_SHM_C_API tf2_shm_status tf2_shm_buffer_open(
  const tf2_shm_namespace_options *options, tf2_shm_buffer **out);

/** Stop the client and wake its lookups. May run concurrently with lookups. */
TF2_SHM_C_API void tf2_shm_buffer_stop(tf2_shm_buffer *buffer);

/** Release the client after its callers have finished. NULL is accepted. */
TF2_SHM_C_API void tf2_shm_buffer_destroy(tf2_shm_buffer *buffer);

/** Look up target-from-source. Time zero selects latest and timeout zero checks once.
 *  Positive timeout is measured on a monotonic clock. Writes *out only on success.
 *  The same buffer may be used for concurrent lookups.
 */
TF2_SHM_C_API tf2_shm_status tf2_shm_lookup(
  const tf2_shm_buffer *buffer, const char *target, const char *source,
  int64_t timestamp_ns, int64_t timeout_ns, tf2_shm_pose *out);

/** Acquire exclusive writer ownership. NULL options use defaults.
 *  On failure, *out is NULL. Pass an output slot that does not own a live handle.
 *  The caller must serialize all operations on a writer handle.
 */
TF2_SHM_C_API tf2_shm_status tf2_shm_writer_open(
  const tf2_shm_writer_options *options, tf2_shm_writer **out);

/** Also reserve fixed dynamic edges for direct writers. The edge names are copied. */
TF2_SHM_C_API tf2_shm_status tf2_shm_writer_open_with_direct_edges(
  const tf2_shm_writer_options *options, const tf2_shm_direct_edge *edges,
  size_t edge_count, tf2_shm_writer **out);

/** A named input queue. Zero capacities use defaults. All strings are copied. */
typedef struct tf2_shm_transform_queue
{
  const char *name;
  const char *const *child_prefixes;
  size_t prefix_count;
  uint32_t queue_capacity;
  uint32_t ring_capacity;
  uint32_t max_children;
} tf2_shm_transform_queue;

typedef struct tf2_shm_queue_stats
{
  uint64_t submitted, depth, high_water, refused, accepted, rejected, stale_epoch, discarded;
  uint32_t children;
} tf2_shm_queue_stats;

/** Open the graph owner with optional direct reservations and named input queues. */
TF2_SHM_C_API tf2_shm_status tf2_shm_writer_open_with_inputs(
  const tf2_shm_writer_options *options, const tf2_shm_direct_edge *edges, size_t edge_count,
  const tf2_shm_transform_queue *queues, size_t queue_count, tf2_shm_writer **out);

TF2_SHM_C_API tf2_shm_status tf2_shm_writer_queue_stats(
  const tf2_shm_writer *writer, const char *name, tf2_shm_queue_stats *out);

/** Claim one named input. Serialize calls on this handle. */
TF2_SHM_C_API tf2_shm_status tf2_shm_transform_writer_open(
  const tf2_shm_namespace_options *options, const char *name, tf2_shm_transform_writer **out);

/** OK means queued. Graph insertion runs asynchronously. */
TF2_SHM_C_API tf2_shm_status tf2_shm_transform_writer_try_enqueue(
  tf2_shm_transform_writer *writer, const char *parent, const char *child, const tf2_shm_pose *pose);

/** Submit a timeless transform. The pose timestamp is ignored. */
TF2_SHM_C_API tf2_shm_status tf2_shm_transform_writer_try_enqueue_static(
  tf2_shm_transform_writer *writer, const char *parent, const char *child, const tf2_shm_pose *pose);

/** Enqueue all static and dynamic updates together or none. */
TF2_SHM_C_API tf2_shm_status tf2_shm_transform_writer_try_enqueue_batch(
  tf2_shm_transform_writer *writer, const tf2_shm_transform_update *updates, size_t count);

TF2_SHM_C_API void tf2_shm_transform_writer_destroy(tf2_shm_transform_writer *writer);

/** Claim a configured ring. Returns BUSY if it is claimed or resetting.
 *  Serialize operations on the handle. On failure, *out is NULL.
 */
TF2_SHM_C_API tf2_shm_status tf2_shm_ring_writer_open(
  const tf2_shm_namespace_options *options, const char *parent, const char *child,
  tf2_shm_ring_writer **out);

/** Append a pose for the edge selected at open. Destroy and reopen a stale handle. */
TF2_SHM_C_API tf2_shm_status tf2_shm_ring_writer_insert(
  tf2_shm_ring_writer *writer, const tf2_shm_pose *pose);

/** Release the writer claim. NULL is accepted. */
TF2_SHM_C_API void tf2_shm_ring_writer_destroy(tf2_shm_ring_writer *writer);

/** Insert a parent-from-child pose. A nonzero is_static publishes a static transform. */
TF2_SHM_C_API tf2_shm_status tf2_shm_writer_insert(
  tf2_shm_writer *writer, const char *parent, const char *child,
  const tf2_shm_pose *pose, uint8_t is_static);

/** Publish topology once for the ordered batch and write one status per update to results.
 *  TF2_SHM_OK means results were produced, including any per-update errors.
 *  For count zero, updates and results may both be NULL.
 */
TF2_SHM_C_API tf2_shm_status tf2_shm_writer_insert_batch(
  tf2_shm_writer *writer, const tf2_shm_transform_update *updates,
  size_t count, tf2_shm_status *results);

/** Renew the writer's lease, including while input is idle. */
TF2_SHM_C_API tf2_shm_status tf2_shm_writer_heartbeat(tf2_shm_writer *writer);

/** Advance the clock epoch and discard dynamic history. Static transforms are retained. */
TF2_SHM_C_API tf2_shm_status tf2_shm_writer_reset(tf2_shm_writer *writer);

/** Stop the writer, wake readers, and release ownership. NULL is accepted. */
TF2_SHM_C_API void tf2_shm_writer_destroy(tf2_shm_writer *writer);

#undef TF2_SHM_C_API

#ifdef __cplusplus
}
#endif
#include "tf2_shm_c/extended.h"

#endif  /* TF2_SHM_C_TF2_SHM_H_ */
