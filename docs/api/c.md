# C API

Include [`tf2_shm_c/tf2_shm.h`](../../tf2_shm_c/include/tf2_shm_c/tf2_shm.h) and link
`tf2_shm_c::tf2_shm_c`. See [the standalone C example](../native/c.md).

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

## Advanced readers

The public header includes [extended.h](../../tf2_shm_c/include/tf2_shm_c/extended.h).
Zero-initialize all option and query structs. Names are copied or consumed during
each call. Timeouts are nonnegative nanoseconds. A `NULL` cancellation token
disables external cancellation.

### `tf2_shm_buffer_open_with_options(options, out)`

Select namespace, eager mapping, page prefaulting, retry and depth limits,
recent sample count, single-futex fallback and private cache. Numeric zeros
select defaults. Set `disable_recent_samples` to skip the recent sample scan. Passing `NULL` selects all defaults.

### `tf2_shm_lookup_full(buffer, target, target_ns, source, source_ns, fixed, timeout_ns, out)`

Compose two legs at separate times through a fixed frame. The output stamp
comes from the target leg. Zero selects the latest common time on that leg.

### `tf2_shm_lookup_query(buffer, query, timeout_ns, cancel, out)`

Run a named lookup with optional cancellation. For a single time, leave
`fixed` null. Set `fixed` and `target_time_ns` for two times.

```c
tf2_shm_query query = {
  .target = "base_link", .source = "lidar", .source_time_ns = scan_ns,
  .fixed = "odom", .target_time_ns = now_ns
};
tf2_shm_pose pose;
tf2_shm_status status = tf2_shm_lookup_query(buffer, &query, 50000000, NULL, &pose);
```

### `tf2_shm_can_transform(buffer, query, timeout_ns)`

Return `TF2_SHM_OK` when available or the lookup error otherwise.

### `tf2_shm_lookup_matrix(buffer, query, timeout_ns, out)`

Return a timestamped 4×4 matrix with 16 row-major doubles.

### `tf2_shm_lookup_velocity(buffer, tracking, observation, reference, point, point_frame, time_ns, interval_ns, out)`

Estimate linear and angular velocity from history. Supply three doubles for
the reference point, its coordinate frame and the averaging interval.

### `tf2_shm_get_frame_id(buffer, name, out)`

Resolve a frame handle. It contains an ID and a graph generation. Resolve
again after the owner restarts.

### `tf2_shm_get_parent(buffer, child, stamp_ns, out)`

Get the historical parent handle. An unresolved frame or absent parent
returns `TF2_SHM_UNKNOWN_FRAME`.

### `tf2_shm_preload(buffer, frame)`

Map storage for a resolved frame.

### `tf2_shm_prepare(buffer, target, source)`

Warm the latest path between two handles.

### `tf2_shm_lookup_handles(buffer, path, stamp_ns, timeout_ns, out)`

Look up a pose through a `tf2_shm_path` of resolved frame handles.
A zero fixed handle uses a single time. For two times, set the fixed
handle and target timestamp in the path.

### `tf2_shm_lookup_batch(buffer, path, stamps, count, points, out, completed)`

Query one path at `count` source times without waiting. Pass `NULL` for
`points` and allocate 16 doubles per output matrix, or supply XYZ triples
and allocate three doubles per output point. Check `*completed` even on
failure. Only that prefix is valid.

```c
tf2_shm_path path = {0};
if (tf2_shm_get_frame_id(buffer, "map", &path.target) == TF2_SHM_OK &&
    tf2_shm_get_frame_id(buffer, "lidar", &path.source) == TF2_SHM_OK) {
  const int64_t times[] = {100, 200};
  const double points[] = {1, 0, 0, 2, 0, 0};
  double transformed[6];
  size_t completed;
  tf2_shm_status status = tf2_shm_lookup_batch(
    buffer, &path, times, 2, points, transformed, &completed);
  /* Consume completed points, then handle status. */
}
```

### `tf2_shm_clear_cache(buffer)`

Drop cached mappings. The next lookup reattaches as needed.

## Graph inspection

Array queries take `out, capacity, count`. Pass `NULL, 0, &count` to
measure. On `TF2_SHM_BUFFER_TOO_SMALL`, allocate space for `count` entries
and retry. The graph can grow between calls. Insufficient capacity leaves
the array untouched.

### `tf2_shm_discovery_name(buffer)`

Borrow the discovery name until buffer destruction.

### `tf2_shm_get_buffer_info(buffer, out, incompatible_abi)`

Read the graph version, limits, frame counts and storage totals. Pass a
`uint32_t *` for the observed incompatible ABI or `NULL` to omit it.

### `tf2_shm_frame_topology(buffer, out, capacity, count)`

Copy frame IDs, names, current parent IDs and storage descriptors.

### `tf2_shm_frame_chain(buffer, query, out, capacity, count)`

Copy the frame names traversed by a single-time or two-time query.

### `tf2_shm_get_frame_history(buffer, name, out)`

Read the frame descriptor, parent name and history statistics for a child.

### `tf2_shm_frame_histories(buffer, out, capacity, count)`

Copy the histories for the entire graph. The native snapshot is empty
when unavailable. Use `tf2_shm_get_buffer_info` to diagnose availability.

### `tf2_shm_inspect_lookup(buffer, target, source, stamp_ns, out)`

Inspect a lookup even when it fails. Check the function status first,
then `out->status` for the lookup result. Failure details include unknown
frames or the blocked child, its parent and available time range.

## Waits and cancellation

### `tf2_shm_wait_for_graph_change(buffer, since, timeout_ns, cancel, out)`

Pass a zero version for the first available graph, then the previous
version to wait for a topology change or owner replacement.

### `tf2_shm_wait_for_transform_change(buffer, target, source, previous, timeout_ns, cancel, out)`

Pass `NULL` for the first available pose or a previous pose to wait for change.

### `tf2_shm_cancellation_create(out)`

Create a one-shot token that can be shared across waits.

### `tf2_shm_cancel(token)`

Interrupt waits using this token. Safe to repeat.

### `tf2_shm_cancelled(token)`

Return a nonzero value once signalled.

### `tf2_shm_cancellation_fd(token)`

Borrow a descriptor that becomes readable on cancellation. Leave it unread.

### `tf2_shm_cancellation_destroy(token)`

Release the token once all callers using it have returned.

### `tf2_shm_lookup_async(buffer, query, timeout_ns, out)`

Start a lookup and return an owned request. The library copies the query
and checks immediately. A pending request uses the shared native waiter
where possible, or a dedicated blocking thread when the waiter cannot
serve it. Stopping or destroying the buffer wakes pending requests.

### `tf2_shm_request_fd(request)`

Poll the borrowed descriptor for `POLLIN` until completion. Do not read
or close it. The request owns the descriptor.

### `tf2_shm_request_result(request, out)`

Return `TF2_SHM_PENDING` while waiting. The final status and any successful
pose remain available until destruction.

### `tf2_shm_request_cancel(request)`

Complete a pending request with `TF2_SHM_CANCELLED`. An earlier result wins.

### `tf2_shm_request_destroy(request)`

Cancel if pending, join any fallback thread, and release the handle.
Finish other calls on the request before destruction.

## Writer configuration and monitoring

### `tf2_shm_writer_open_configured(config, out)`

Supply `tf2_shm_writer_config` with writer options, direct edges, input
queues and per-child capacity overrides. Set `preallocate_configured` to
reserve configured storage at startup. Specify each capacity once.

### `tf2_shm_writer_insert_detailed(writer, updates, count, results)`

As with batch insertion, check each result. A `tf2_shm_insertion` also
reports whether topology changed and the previous timestamp.

### `tf2_shm_writer_is_delegated(writer, child, out)`

Check whether a direct writer or queue owns this child.

### `tf2_shm_writer_graph(writer, graph, out, capacity, count)`

Copy the instance name, revision, ABI and frame descriptors.

### `tf2_shm_writer_get_stats(writer, out)`

Read insertion, rejection, allocation and reset counters.

### `tf2_shm_writer_frame_stats(writer, id, out)`

Read history and wake counters using a numeric frame ID.

### `tf2_shm_writer_queues(writer, out, capacity, count)`

Copy every input queue's name and counters in name order.

### `tf2_shm_writer_stop(writer)`

Stop the graph and wake readers. Still call `tf2_shm_writer_destroy` to free the handle.

### `tf2_shm_queue_monitor_open(options, instance, queue, capacity, out)`

Attach to a queue using the namespace options, `info.version.instance`
from the reader, queue name and configured queue capacity.

### `tf2_shm_queue_monitor_observe(monitor)`

Capture the current publication counter.

### `tf2_shm_queue_monitor_wait(monitor, observed, timeout_ns)`

Wait for the counter to change. Several publications may share a wakeup.

### `tf2_shm_queue_monitor_destroy(monitor)`

Release the monitor after its waiters have returned.

## Optional models

Include [model.h](../../tf2_shm_c/include/tf2_shm_c/model.h) when the C
library was built [with model support](../model-loaders.md#c-api).

- `tf2_shm_model_supports(format)` checks whether a file parser is enabled.
- `tf2_shm_model_create(out)` creates an empty model.
- `tf2_shm_model_load_file(model, path, prefix)` merges a file by extension.
- `tf2_shm_model_load_string(model, text, format, prefix)` merges an in-memory description.
- `tf2_shm_model_add(model, parent, child, pose)` sets or replaces a static edge.
- `tf2_shm_model_merge(model, other)` applies another model as overrides by child.
- `tf2_shm_model_size(model)` returns the number of fixed edges.
- `tf2_shm_model_get(model, index, out)` borrows edge names until mutation or destruction.
- `tf2_shm_model_apply(model, writer)` validates and publishes one batch.
- `tf2_shm_model_destroy(model)` frees the model and leaves published poses intact.

## Pose math and utilities

Use unit quaternions for pose operations.

- `tf2_shm_pose_normalize(pose)` validates finite values and normalizes a near-unit quaternion in place.
- `tf2_shm_pose_inverse(pose, out)` reverses a transform.
- `tf2_shm_pose_compose(lhs, rhs, out)` applies the right pose first and keeps the left timestamp.
- `tf2_shm_pose_interpolate(first, second, fraction, out)` interpolates pose and stamp for fractions from zero to one.
- `tf2_shm_pose_apply(pose, point, out)` transforms an XYZ triple.
- `tf2_shm_pose_matrix(pose, out)` returns a timestamped row-major matrix.
- `tf2_shm_ring_size_bytes(capacity)` returns the unrounded ring size, or zero for invalid capacity.
- `tf2_shm_monotonic_now_ns()` reads the local monotonic clock.
- `tf2_shm_registry_abi_version()` returns the expected registry ABI.
- `tf2_shm_futex_waitv_supported()` checks native vector-wait support.
