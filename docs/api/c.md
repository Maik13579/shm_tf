# C API

Include [`tf2_shm_c/tf2_shm.h`](../../tf2_shm_c/include/tf2_shm_c/tf2_shm.h) and link
`tf2_shm_c::tf2_shm_c`. See [the standalone C example](../standalone-c.md).

Zero-initialize option structs for defaults. `tf2_shm_namespace_options`
selects the namespace, prefix, and domain. Set `use_domain_id` for an explicit
domain, including 0. `tf2_shm_writer_options` adds frame limits, default ring
capacity, lease in milliseconds, and a shared-memory budget in bytes. Serialize
calls on each writer handle. Readers support concurrent lookups.

`tf2_shm_pose` holds a signed nanosecond timestamp, translation in metres,
and a quaternion in XYZW order. Lookups return target-from-source and writes
take parent-from-child.

See [static models](../model-loaders.md#c-api) for the optional URDF, YAML and JSON loaders.

## Reader

### `tf2_shm_buffer_open(options, out)`

Create a read-only client even if the writer is offline. Pass `NULL` for default options. The function stores a handle in `*out` on success and `NULL` on failure. Use an output slot that does not own another handle.

### `tf2_shm_lookup(buffer, target, source, timestamp_ns, timeout_ns, out)`

Write the transform to `*out` on success. Time 0 selects the latest common time. Timeout 0 checks without blocking and a positive timeout uses a monotonic deadline. The return status identifies failures such as missing history, disconnection, or timeout.

### `tf2_shm_buffer_stop(buffer)`

Stop this client and wake its lookups. Call it from another thread before joining threads that might be blocked in a lookup.

### `tf2_shm_buffer_destroy(buffer)`

Release the client after its callers finish. Accepts `NULL`.

## Graph writer

### `tf2_shm_writer_open(options, out)`

Acquire exclusive namespace ownership. Pass `NULL` for default options. An existing owner produces `TF2_SHM_NAMESPACE_IN_USE`. On failure, `*out` is `NULL`.

### `tf2_shm_writer_open_with_direct_edges(options, edges, edge_count, out)`

Open a writer and reserve fixed dynamic edges. Each `tf2_shm_direct_edge` names a parent and child and optionally overrides capacity. Names are copied. Open a separate ring-writer handle to publish to a reserved edge.

### `tf2_shm_writer_insert(writer, parent, child, pose, is_static)`

Publish one pose. A nonzero `is_static` selects static storage. A child keeps its first publication mode. Existing dynamic timestamps keep the first pose. A reserved dynamic child returns `TF2_SHM_DELEGATED`.

### `tf2_shm_writer_insert_batch(writer, updates, count, results)`

Process `count` entries of type `tf2_shm_transform_update` in order. Each supplies `parent`, `child`, `pose`, and `is_static`. Provide space for `count` statuses. `TF2_SHM_OK` means the array was filled. Check each status for success, rejection, or a storage error. Valid entries still run after an individual failure. Null frame names are invalid entries. All accepted topology changes share one revision, and each ring publishes its samples independently. For a count of zero, both arrays may be `NULL`.

```c
const tf2_shm_transform_update updates[] = {
  {"map", "mount", {1, {0, 0, 0}, {0, 0, 0, 1}}, 1},
  {"mount", "sensor", {100, {1, 0, 0}, {0, 0, 0, 1}}, 0},
};
tf2_shm_status results[2];
tf2_shm_status batch_status = tf2_shm_writer_insert_batch(writer, updates, 2, results);
```

### `tf2_shm_writer_heartbeat(writer)`

Renew the writer lease. Call it periodically even when there are no samples.

### `tf2_shm_writer_reset(writer)`

Advance the clock epoch and discard dynamic history while retaining static poses. Use this when the timestamp source moves backward.

### `tf2_shm_writer_destroy(writer)`

Stop the writer, wake readers, and release the namespace. Accepts `NULL`.

## Transform writers

### `tf2_shm_writer_open_with_inputs(options, edges, edge_count, queues, queue_count, out)`

Create a graph owner with optional fixed edges and an array of `tf2_shm_transform_queue` entries. Zero queue capacity selects 128. [Configure prefix ownership and history](../transform-writers.md).

### `tf2_shm_writer_queue_stats(writer, name, out)`

Copy the named queue's counters into a caller-owned `tf2_shm_queue_stats`.

### `tf2_shm_transform_writer_open(options, name, out)`

Claim an existing queue. Serialize operations on the returned handle.

### `tf2_shm_transform_writer_try_enqueue(writer, parent, child, pose)`

Submit a dynamic observation. `TF2_SHM_OK` means queued. `TF2_SHM_QUEUE_FULL` indicates backpressure. Reopen the handle on `TF2_SHM_STALE_HANDLE`.

### `tf2_shm_transform_writer_try_enqueue_static(writer, parent, child, pose)`

Queue a timeless pose. The function ignores `pose->timestamp_ns`. Return codes match the dynamic submission function.

### `tf2_shm_transform_writer_try_enqueue_batch(writer, updates, count)`

Enqueue static and dynamic updates together or refuse the batch. Graph insertion can reject individual observations later.

### `tf2_shm_transform_writer_destroy(writer)`

Release the producer claim. Pending observations remain with the owner.

## Direct ring writer

### `tf2_shm_ring_writer_open(options, parent, child, out)`

Claim a configured dynamic ring for its fixed parent. Returns `TF2_SHM_BUSY` if it is claimed or resetting. On failure, `*out` is `NULL`.

### `tf2_shm_ring_writer_insert(writer, pose)`

Append to the claimed ring. On `TF2_SHM_STALE_HANDLE`, destroy the handle and reopen against the replacement writer.

### `tf2_shm_ring_writer_destroy(writer)`

Release the writer claim so another writer can take it. Accepts `NULL`.

## Status

### `tf2_shm_status_string(status)`

Return library-owned text for a status code. The caller does not free it. The [header](../../tf2_shm_c/include/tf2_shm_c/tf2_shm.h) lists the status values.
