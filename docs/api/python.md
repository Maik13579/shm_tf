# Native Python API

Import from `tf2_shm`. The [standalone Python guide](../standalone-python.md)
shows how to run a writer and a reader. Timestamps are integer nanoseconds and
numeric timeouts are seconds. Time 0 selects the latest common time, and timeout
0 checks without blocking. Lookup failures usually raise `TransformError`, with
a `Status` in its `status` attribute. Translation uses metres and quaternions
use XYZW order. Matrix and point-array methods require NumPy.

See [static models](../model-loaders.md#python) for the optional URDF, YAML and JSON loaders.

## Buffer

### `Buffer(**options)`

Create a read-only client and optionally use it with `with`. Match `domain_id`, `shm_namespace`, and `shm_prefix` to the writer. Mapping and lookup options include `eager_mapping`, `prefault`, `max_retries`, `max_depth`, and `recent_samples`. Matching buffers default to `use_shared_backend=True`.

### `Buffer.close()`

Stop this client and wake its lookups. A context manager closes it on exit.

### `Buffer.get_frame_id(frame_name)`

Return a `FrameHandle` scoped to the current writer instance. An unknown frame raises `TransformError`. Resolve handles again after a restart.

### `Buffer.preload(frame)`

Map one ring using a frame name or handle. Raises `TransformError` if mapping or resolution fails.

### `Buffer.prepare(target_frame, source_frame)`

Map the rings and cache the current path between two names or handles. Raises `TransformError` if preparation fails.

### `Buffer.lookup_pose(target_frame, source_frame, timestamp_ns, timeout=0.0, *, return_timestamp=False)`

Return `(translation, quaternion_xyzw)` mapping source into target. Set `return_timestamp=True` to get `(resolved_timestamp_ns, translation, quaternion_xyzw)`. Accepts names or handles.

### `Buffer.lookup_transform(...)`

Alias for `lookup_pose` with the same arguments and tuple result.

### `Buffer.lookup_matrix(target_frame, source_frame, timestamp_ns, timeout=0.0)`

Return a NumPy 4×4 homogeneous matrix. Accepts frame names or handles.

### `Buffer.lookup_pose_full(target_frame, target_time, source_frame, source_time, fixed_frame, timeout=0.0, *, return_timestamp=False)`

Compose source-to-fixed at `source_time` with fixed-to-target at `target_time`. Times are nanoseconds, with zero selecting latest on either leg. The optional timestamp is the target leg's resolved time.

### `Buffer.lookup_transform_full(...)`

Alias for `lookup_pose_full` with the same arguments and tuple result.

### `Buffer.lookup_matrix_full(target_frame, target_time, source_frame, source_time, fixed_frame, timeout=0.0)`

Run the two-time lookup through `fixed_frame` and return a NumPy 4×4 matrix.

### `Buffer.can_transform(target_frame, source_frame, timestamp_ns, timeout=0.0, return_debug_tuple=False)`

Return whether the pose can be resolved. Set `return_debug_tuple=True` for `(success, reason)`.

### `Buffer.can_transform_full(target_frame, target_time, source_frame, source_time, fixed_frame, timeout=0.0, return_debug_tuple=False)`

Check the two-time lookup. Set `return_debug_tuple=True` for `(success, reason)`.

### `Buffer.lookup_matrices(target_frame, source_frame, timestamps_ns)`

Return an `(N, 4, 4)` NumPy array in timestamp input order. A lookup failure raises `TransformError` with the failing batch index.

### `Buffer.lookup_matrices_full(target_frame, target_time, source_frame, timestamps_ns, fixed_frame)`

Return an `(N, 4, 4)` matrix array with one source timestamp per row and one common target time.

### `Buffer.transform_points(target_frame, source_frame, points, timestamps_ns)`

Map an `(N, 3)` array of XYZ points at the matching timestamps into the target frame. Returns an `(N, 3)` NumPy array.

### `Buffer.transform_points_full(target_frame, target_time, source_frame, points, timestamps_ns, fixed_frame)`

Map each point at its corresponding source time through `fixed_frame` into one target time. Use this to deskew timestamped points.

### `Buffer.buffer_info()`

Return a `BufferInfo` with instance, revision, frame counts, and shared-memory sizes for the active writer. Raises `RegistryAbiMismatch`, a `TransformError` with `listener_abi` and `expected_abi`, when the listener uses a different registry ABI.

### `Buffer.discovery_name`

The POSIX name of the discovery object. Read this property without parentheses.

### `Buffer.inspect_lookup(target_frame, source_frame, timestamp_ns=0)`

Return a nonblocking `LookupInspection` with status, unknown-frame flags, and retained time bounds for a limiting ring when available.

### `Buffer.frame_topology(*, include_types=False)`

Return a dictionary of frame names to parent names. A root has parent `None`. With `include_types=True`, values are `(parent, is_static)` and `is_static` is `None` when a frame has no ring.

### `Buffer.frame_info(frame_name)`

Return `FrameInfo` for one frame, including current parent, capacity, sample count, and oldest/newest timestamps. Bounds are `None` for empty histories.

### `Buffer.frame_chain(target_frame, source_frame, timestamp_ns=0)`

Return frame names along the path from source to target at the requested time.

### `Buffer.wait_for_graph_change(since=None, timeout=0.0, *, cancellation=None)`

Return a `GraphVersion` containing the listener instance and revision. Omit `since` for the first available graph. Timeout returns `None`. Cancellation and shutdown raise `TransformError`.

### `Buffer.watch_pose(target_frame, source_frame)`

Yield `(timestamp_ns, translation, quaternion_xyzw)` for the latest pose and again when pose or time changes. Advancing the iterator waits for the next update. Closure and shutdown surface through `TransformError`.

## Graph writer

### `GraphWriter(**options)`

Acquire namespace ownership, optionally with `with`. Set `max_frames`, `default_capacity`, `capacities`, `preallocate_configured`, `max_shm_bytes`, `liveness_lease_ms`, and `direct_writers` as needed. `direct_writers` maps a reserved child to its fixed parent.

### `GraphWriter.insert(parent, child, timestamp_ns, translation, quaternion_xyzw, *, is_static=False)`

Write a parent-from-child pose. `Insertion` has `status`, `topology_changed`, and `previous_timestamp_ns`. The previous timestamp is meaningful when a previous sample was available. A child keeps its first publication mode.

### `GraphWriter.insert_batch(updates)`

Pass `TransformUpdate` objects to receive one `BatchInsertion` per input in order.
Each outcome has `error` (an error message or `None`) and `result` (an `Insertion`).
Check `error` first. Invalid frame or pose data can fail one entry while later
entries still succeed. All accepted topology changes use one revision, and each
ring publishes independently.

```python
from tf2_shm import TransformUpdate

identity = (0, 0, 0, 1)
outcomes = writer.insert_batch([
    TransformUpdate('map', 'mount', 1, (0, 0, 0), identity, is_static=True),
    TransformUpdate('mount', 'sensor', 100, (1, 0, 0), identity),
])
```

### `TransformUpdate(parent, child, timestamp_ns, translation, quaternion_xyzw, *, is_static=False)`

Create a single batch input. Supply three translation elements and four quaternion elements. The input values are available as read-only attributes.

### `GraphWriter.heartbeat()`

Renew the writer lease while producing samples or waiting for new input.

### `GraphWriter.reset()`

Advance the clock epoch and discard dynamic history. Retain static poses.

### `GraphWriter.close()`

Stop the writer, wake readers, and release the namespace. Exiting a context manager also closes it.

## Transform writers

### `TransformWriterOptions(child_prefixes, *, queue_capacity=128, ring_capacity=0, max_children=0)`

Pass a dictionary of queue names and options as `GraphWriter(transform_writers=...)`. See [queue sizing and ownership](../transform-writers.md).

### `GraphWriter.queue_stats()`

Get a list of `QueueStats` snapshots ordered by queue name.

### `TransformWriter(name, *, domain_id=None, shm_namespace="default", shm_prefix="tf2_shm")`

Exclusively claim a running owner's named input. Supports a context manager.

### `TransformWriter.try_enqueue(parent, child, timestamp_ns, translation, quaternion_xyzw)`

Submit one dynamic pose and return an `EnqueueStatus`. Possible results are `QUEUED`, `FULL`, `INVALID`, `BUSY`, `LISTENER_UNAVAILABLE` and `STALE_HANDLE`. The return value describes queue submission only.

### `TransformWriter.try_enqueue_static(parent, child, translation, quaternion_xyzw)`

Queue a timeless pose and return an `EnqueueStatus`. Resubmit it if the graph owner restarts.

### `TransformWriter.try_enqueue_batch(updates)`

Mix dynamic and static `TransformUpdate` values in one submission. Use `is_static=True` for static entries. The queue refuses the whole batch if any entry is invalid or if space is insufficient.

### `TransformWriter.close()`

Release the claim. Further submissions on this handle raise `RuntimeError`.

## Direct writers and utilities

### `DirectRingWriter(parent, child, *, domain_id=None, shm_namespace='default', shm_prefix='tf2_shm')`

Claim a configured dynamic ring. The parent must match its configured parent. Use it with `with` to release the claim automatically.

### `DirectRingWriter.insert(timestamp_ns, translation, quaternion_xyzw)`

Append to the claimed ring. Returns `InsertStatus`. Reopen the handle after `STALE_HANDLE`.

### `DirectRingWriter.close()`

Release the claim.

### `Cancellation.cancel()`

Signal a one-shot cancellation token for a blocking operation that accepts it.

### `futex_waitv_supported()`

Return whether the process can use the vector futex syscall.

### `ring_size_bytes(capacity)`

Return a ring's logical byte size for the requested capacity, before page rounding.
