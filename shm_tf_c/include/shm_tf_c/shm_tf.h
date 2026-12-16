/* Copyright 2026 Maik Knof
 * SPDX-License-Identifier: Apache-2.0
 * Maintainer: Maik Knof
 */

/** @file
 *  @brief Read and publish shared-memory transforms from C on Linux.
 */
#ifndef SHM_TF_C_SHM_TF_H_
#define SHM_TF_C_SHM_TF_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SHM_TF_C_API __attribute__((visibility("default")))

typedef struct shm_tf_buffer shm_tf_buffer;
typedef struct shm_tf_writer shm_tf_writer;
typedef struct shm_tf_ring_writer shm_tf_ring_writer;
typedef struct shm_tf_transform_writer shm_tf_transform_writer;

/** Fixed-width status type for callers and foreign-function interfaces. */
typedef int32_t shm_tf_status;
enum
{
  SHM_TF_OK = 0,
  SHM_TF_UNKNOWN_FRAME = 1,
  SHM_TF_DISCONNECTED = 2,
  SHM_TF_PAST = 3,
  SHM_TF_FUTURE = 4,
  SHM_TF_EMPTY = 5,
  SHM_TF_BUSY = 6,
  SHM_TF_CYCLE = 7,
  SHM_TF_LISTENER_UNAVAILABLE = 8,
  SHM_TF_MAPPING_ERROR = 9,
  SHM_TF_STALE_HANDLE = 10,
  SHM_TF_STOPPED = 11,
  SHM_TF_TIMEOUT = 12,
  SHM_TF_INVALID_ARGUMENT = 13,
  SHM_TF_WAIT_ERROR = 14,
  SHM_TF_CANCELLED = 15,
  SHM_TF_OLDER = 16,
  SHM_TF_DUPLICATE = 17,
  SHM_TF_CONFLICT = 18,
  SHM_TF_EXHAUSTED = 19,
  SHM_TF_REGISTRY_FULL = 20,
  SHM_TF_SHM_BUDGET_EXCEEDED = 21,
  SHM_TF_NAMESPACE_IN_USE = 22,
  SHM_TF_NO_MEMORY = 23,
  SHM_TF_SYSTEM_ERROR = 24,
  SHM_TF_INTERNAL_ERROR = 25,
  SHM_TF_DELEGATED = 26,
  SHM_TF_QUEUE_FULL = 27,
  SHM_TF_BUFFER_TOO_SMALL = 28,
  SHM_TF_PENDING = 29
};

/** Zero-initialize options to use defaults. Strings are copied during open. */
typedef struct shm_tf_namespace_options
{
  const char *shm_namespace;  /**< NULL uses "default". */
  const char *shm_prefix;      /**< NULL uses "shm_tf". */
  uint64_t domain_id;
  uint8_t use_domain_id;      /**< Zero uses ROS_DOMAIN_ID, or 0 if unset. */
} shm_tf_namespace_options;

typedef struct shm_tf_writer_options
{
  shm_tf_namespace_options namespace_options;
  uint32_t max_frames;        /**< Zero uses the native default. */
  uint32_t default_capacity;  /**< Zero uses the native default. */
  uint32_t liveness_lease_ms; /**< Zero uses the native default. */
  uint64_t max_shm_bytes;     /**< Zero means unlimited. */
} shm_tf_writer_options;

typedef struct shm_tf_direct_edge
{
  const char *parent;
  const char *child;
  uint32_t capacity;  /**< Zero uses the default capacity. */
} shm_tf_direct_edge;

/** Target-from-source pose, with translation in meters and an XYZW quaternion. */
typedef struct shm_tf_pose
{
  int64_t timestamp_ns;
  double translation[3];
  double quaternion_xyzw[4];
} shm_tf_pose;

/** One parent-from-child update in a writer batch. */
typedef struct shm_tf_transform_update
{
  const char *parent;
  const char *child;
  shm_tf_pose pose;
  uint8_t is_static;
} shm_tf_transform_update;

/** Return a static string. The caller does not free it. */
SHM_TF_C_API const char *shm_tf_status_string(shm_tf_status status);

/** Create a read-only client, even before a writer starts. NULL options use defaults.
 *  On failure, *out is NULL. Pass an output slot that does not own a live handle.
 */
SHM_TF_C_API shm_tf_status shm_tf_buffer_open(
  const shm_tf_namespace_options *options, shm_tf_buffer **out);

/** Stop the client and wake its lookups. May run concurrently with lookups. */
SHM_TF_C_API void shm_tf_buffer_stop(shm_tf_buffer *buffer);

/** Release the client after its callers have finished. NULL is accepted. */
SHM_TF_C_API void shm_tf_buffer_destroy(shm_tf_buffer *buffer);

/** Look up target-from-source. Time zero selects latest and timeout zero checks once.
 *  Positive timeout is measured on a monotonic clock. Writes *out only on success.
 *  The same buffer may be used for concurrent lookups.
 */
SHM_TF_C_API shm_tf_status shm_tf_lookup(
  const shm_tf_buffer *buffer, const char *target, const char *source,
  int64_t timestamp_ns, int64_t timeout_ns, shm_tf_pose *out);

/** Acquire exclusive writer ownership. NULL options use defaults.
 *  On failure, *out is NULL. Pass an output slot that does not own a live handle.
 *  The caller must serialize all operations on a writer handle.
 */
SHM_TF_C_API shm_tf_status shm_tf_writer_open(
  const shm_tf_writer_options *options, shm_tf_writer **out);

/** Also reserve fixed dynamic edges for direct writers. The edge names are copied. */
SHM_TF_C_API shm_tf_status shm_tf_writer_open_with_direct_edges(
  const shm_tf_writer_options *options, const shm_tf_direct_edge *edges,
  size_t edge_count, shm_tf_writer **out);

/** A named input queue. Zero capacities use defaults. All strings are copied. */
typedef struct shm_tf_transform_queue
{
  const char *name;
  const char *const *child_prefixes;
  size_t prefix_count;
  uint32_t queue_capacity;
  uint32_t ring_capacity;
  uint32_t max_children;
} shm_tf_transform_queue;

typedef struct shm_tf_queue_stats
{
  uint64_t submitted, depth, high_water, refused, accepted, rejected, stale_epoch, discarded;
  uint32_t children;
} shm_tf_queue_stats;

/** Open the graph owner with optional direct reservations and named input queues. */
SHM_TF_C_API shm_tf_status shm_tf_writer_open_with_inputs(
  const shm_tf_writer_options *options, const shm_tf_direct_edge *edges, size_t edge_count,
  const shm_tf_transform_queue *queues, size_t queue_count, shm_tf_writer **out);

SHM_TF_C_API shm_tf_status shm_tf_writer_queue_stats(
  const shm_tf_writer *writer, const char *name, shm_tf_queue_stats *out);

/** Claim one named input. Serialize calls on this handle. */
SHM_TF_C_API shm_tf_status shm_tf_transform_writer_open(
  const shm_tf_namespace_options *options, const char *name, shm_tf_transform_writer **out);

/** OK means queued. Graph insertion runs asynchronously. */
SHM_TF_C_API shm_tf_status shm_tf_transform_writer_try_enqueue(
  shm_tf_transform_writer *writer, const char *parent, const char *child, const shm_tf_pose *pose);

/** Submit a timeless transform. The pose timestamp is ignored. */
SHM_TF_C_API shm_tf_status shm_tf_transform_writer_try_enqueue_static(
  shm_tf_transform_writer *writer, const char *parent, const char *child, const shm_tf_pose *pose);

/** Enqueue all static and dynamic updates together or none. */
SHM_TF_C_API shm_tf_status shm_tf_transform_writer_try_enqueue_batch(
  shm_tf_transform_writer *writer, const shm_tf_transform_update *updates, size_t count);

SHM_TF_C_API void shm_tf_transform_writer_destroy(shm_tf_transform_writer *writer);

/** Claim a configured ring. Returns BUSY if it is claimed or resetting.
 *  Serialize operations on the handle. On failure, *out is NULL.
 */
SHM_TF_C_API shm_tf_status shm_tf_ring_writer_open(
  const shm_tf_namespace_options *options, const char *parent, const char *child,
  shm_tf_ring_writer **out);

/** Append a pose for the edge selected at open. Destroy and reopen a stale handle. */
SHM_TF_C_API shm_tf_status shm_tf_ring_writer_insert(
  shm_tf_ring_writer *writer, const shm_tf_pose *pose);

/** Release the writer claim. NULL is accepted. */
SHM_TF_C_API void shm_tf_ring_writer_destroy(shm_tf_ring_writer *writer);

/** Insert a parent-from-child pose. A nonzero is_static publishes a static transform. */
SHM_TF_C_API shm_tf_status shm_tf_writer_insert(
  shm_tf_writer *writer, const char *parent, const char *child,
  const shm_tf_pose *pose, uint8_t is_static);

/** Publish topology once for the ordered batch and write one status per update to results.
 *  SHM_TF_OK means results were produced, including any per-update errors.
 *  For count zero, updates and results may both be NULL.
 */
SHM_TF_C_API shm_tf_status shm_tf_writer_insert_batch(
  shm_tf_writer *writer, const shm_tf_transform_update *updates,
  size_t count, shm_tf_status *results);

/** Renew the writer's lease, including while input is idle. */
SHM_TF_C_API shm_tf_status shm_tf_writer_heartbeat(shm_tf_writer *writer);

/** Advance the clock epoch and discard dynamic history. Static transforms are retained. */
SHM_TF_C_API shm_tf_status shm_tf_writer_reset(shm_tf_writer *writer);

/** Stop the writer, wake readers, and release ownership. NULL is accepted. */
SHM_TF_C_API void shm_tf_writer_destroy(shm_tf_writer *writer);

#undef SHM_TF_C_API

#ifdef __cplusplus
}
#endif
#include "shm_tf_c/extended.h"

#endif  /* SHM_TF_C_SHM_TF_H_ */
