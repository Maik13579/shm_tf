# Native C++ API

Include [`buffer.hpp`](../../tf2_shm_core/include/tf2_shm_core/buffer.hpp)
for reading and [`graph.hpp`](../../tf2_shm_core/include/tf2_shm_core/graph.hpp)
for writing. Link `tf2_shm_core::tf2_shm_core`. See [the standalone C++ example](../standalone-cpp.md).

A `Timestamp` is a signed integer in nanoseconds. Buffer timeouts use
`std::chrono::nanoseconds` on a monotonic clock. A pose transforms coordinates
from source into target. In a write, those frames are the child and parent.

See [static models](../model-loaders.md#c) for the optional URDF, YAML and JSON loaders.

## Buffer

### `Buffer(options = {})`

Open a read-only client, even before the writer starts. Match its namespace, prefix, and domain. `BufferOptions` also selects eager mapping, page prefaulting, lookup limits, and backend reuse. The buffer supports concurrent lookups.

### `Buffer::lookupTransform(...)`

Pass `target, source, stamp[, timeout]` for one time, or `target, target_time, source, source_time, fixed[, timeout]` for two times. Zero selects the latest common time on the corresponding leg. The two-time result carries the target leg's timestamp. Overloads take names or resolved handles and include interruptible variants. Check `Result::status` or its boolean conversion before using `pose` and `timestamp`. Timeout zero checks without waiting.

### `Buffer::canTransform(...)`

Accept the lookup arguments and return `true` when the corresponding lookup succeeds.

### `Buffer::lookupMatrix(...)`

Return `MatrixResult` with status, resolved timestamp, and a 4×4 homogeneous matrix. The overload taking an `Eigen::Matrix4d &` first argument writes it only on success and returns the underlying lookup result.

### `Buffer::lookupVelocity(tracking, observation, reference, point, point_frame, time, interval)`

Estimate tracking-frame velocity relative to observation over `interval`. The output vectors use `reference` axes. Linear velocity is evaluated at `point` expressed in `point_frame`. Check the status before consuming the vectors.

### `Buffer::batch(...)`

Provide target and source handles, timestamps, count, and output storage. With `points == nullptr`, allocate 16 doubles per input for row-major 4×4 matrices. With interleaved XYZ input, allocate three doubles per result. The full overload adds a target time and fixed frame and reuses the target leg. `BatchResult::completed` counts the output prefix written before an error.

### `Buffer::getFrameId(name)`

Resolve a `FrameHandle`. An unknown frame returns an empty handle. Resolve handles again after the writer restarts.

### `Buffer::preload(frame)`

Map the ring associated with a frame handle before a latency-sensitive lookup. Returns a status.

### `Buffer::prepare(target, source)`

Map and cache the current path between two handles. Returns a status. Later topology changes can invalidate the path.

### `Buffer::inspectLookup(target, source, stamp)`

Run a diagnostic lookup without waiting. The inspection includes status, unknown-frame flags, and retained time bounds for a limiting ring when available.

### `Buffer::frameTopology(output)`

Copy `FrameInfo` descriptors in frame ID order. A lazy reader does not map rings for this operation. Returns a status.

### `Buffer::frameHistory(...)`

Use `frameHistory(name, output[, parent_name])` for one frame or `frameHistory()` for a vector of all frames. Includes capacity, parent, sample count, and time bounds where there is a ring.

### `Buffer::getParent(child, stamp = 0)`

Return the child's parent handle at a historical time or the latest sample. Returns an empty handle when the parent cannot be resolved.

### `Buffer::frameChain(target, target_time, source, source_time, fixed, output)`

Write the frame names along a historical two-leg lookup. Returns a status. For a single time, use that time for both legs and the target as the fixed frame.

### `Buffer::bufferInfo(output)`

Return instance, revision, frame counts, and shared-memory sizes in `BufferInfo`. A lazy reader does not open rings for this operation. An overload accepts an `std::optional<std::uint32_t> *` to report the listener's ABI when it differs from `registry_abi_version`.

### `Buffer::discoveryName()`

Return the POSIX name of the stable discovery object this buffer uses.

### `Buffer::waitForGraphChange(since, current[, timeout, cancellation, check])`

Wait for a new instance or topology revision. An empty `GraphVersion` selects the first available graph. Writes `current` on success. A zero timeout checks once. Timeout, cancellation, and shutdown have distinct statuses.

### `Buffer::waitForTransformChange(target, source, previous, timeout[, cancellation, check])`

Wait for the latest pose or resolved timestamp to differ from `previous`. Pass `nullptr` to get the first available transform. Check the returned `Result::status`.

### `Buffer::observeLookup(...)`

Run a one-time or two-time nonblocking lookup and return the notification counters that can make it ready. Keep the buffer and the observation's snapshot alive while using those counters.

### `Buffer::asyncWaiter()`

Get the graph's shared, lazy `AsyncWaiter` when vector futex waits are available. An empty pointer signals the need for a single-wait fallback. See the [request interface](../../tf2_shm_core/include/tf2_shm_core/async_waiter.hpp).

### `Buffer::clearCache()`

Clear the local cache. Other handles sharing the backend rebuild cached state as needed.

### `Buffer::close()`

Stop this buffer and wake its waiting operations. Other handles remain usable.

## Graph writer

### `GraphWriter(options = {})`

Acquire exclusive namespace ownership. `WriterOptions` sets frame and memory limits, ring sizes, the lease interval, and fixed edges. Serialize calls on each graph writer.

### `GraphWriter::insert(parent, child, timestamp, pose, is_static = false)`

Publish a pose. Check `Insertion::status`. `topology_changed` reports registration or reparenting, and `previous` contains the prior ring timestamp when available. A child keeps its first publication mode. Existing dynamic timestamps preserve the first pose.

### `GraphWriter::insert_batch(updates)`

Pass a vector of `TransformUpdate` objects. Get one `BatchInsertion` per input in
the same order. Check `error` for an `std::exception_ptr` from storing that update,
then check `result` as for `insert`. Later valid entries can still succeed.

```cpp
const auto outcomes = writer.insert_batch({
  {"map", "mount", 1, tf2_shm::Pose{}, true},
  {"mount", "sensor", 100, tf2_shm::Pose{}},
});
```

All successful topology updates use one registry revision. Each ring publishes
and notifies independently. An empty batch leaves the graph as it was.

### `GraphWriter::is_delegated(child)`

Return whether this child is reserved for a direct writer or matches a reserved child prefix.

### `GraphWriter::heartbeat()`

Renew the lease before it expires, including when input is idle.

### `GraphWriter::reset()`

Advance the clock epoch and clear dynamic histories. Retain static poses. A timeout draining a direct writer stops the affected namespace.

### `GraphWriter::stop()`

Mark the namespace offline and wake waiting readers. Destroy the writer to release ownership.

### `GraphWriter::graph()`

Copy current topology, frame metadata, instance name, and revision.

### `GraphWriter::stats()`

Return a snapshot of cumulative counters and memory totals. Rebuild consumers that used the earlier reference-returning ABI.

### `GraphWriter::frame_stats(id)`

Read an edge's retained sample count, time bounds, and wake metrics by frame ID.

## Transform writers

Include `tf2_shm_core/transform_writer.hpp`. Set `WriterOptions::transform_writers` to a map of queue names to `TransformWriterOptions{child_prefixes, queue_capacity, ring_capacity, max_children}`. [Configuration and examples](../transform-writers.md)

### `GraphWriter::queue_stats()`

Return one `QueueStats` snapshot per name, in name order. Counts refer to samples. An owner with no queues returns an empty vector.

### `TransformWriter(space, name)`

Claim a configured input exclusively until destruction. Use the same namespace options as the graph owner. Opening an occupied queue throws `std::system_error` with `EBUSY`.

### `TransformWriter::try_enqueue(parent, child, stamp, pose)`

Return `EnqueueStatus::queued`, `full`, `invalid`, `busy`, `listener_unavailable` or `stale_handle`. Queueing is asynchronous. Retry later on a full queue or a reset in progress. Reopen stale handles.

### `TransformWriter::try_enqueue_static(parent, child, pose)`

Queue a timeless pose with the same return codes as `try_enqueue`. Once inserted it survives producer exit and clock resets. Resubmit after an owner restart.

### `TransformWriter::try_enqueue_batch(updates)`

Submit a vector of static and dynamic `TransformUpdate` values in order. All must fit and pass producer validation together. The owner processes up to 32 at a time and may reject individual samples. Serialize calls on each handle.

### `QueueMonitor(space, instance, name, capacity)`

Map a transform input read-only for a particular graph instance. Get the instance from `Buffer::GraphVersion` and use the configured queue capacity. Recreate the monitor when the instance changes.

### `QueueMonitor::observe_publications()`

Capture a notification before reading the graph and its retained ring sequences. Keep the monitor alive while waiting on this notification. The counter advances once per worker drain with accepted samples. Multiple rings may have changed.

## Direct ring writer

### `DirectRingWriter(options, parent, child)`

Claim one configured dynamic ring. The graph writer owns the topology and enforces the fixed parent. Construction can fail if the ring is missing or already claimed. Destruction releases the claim.

### `DirectRingWriter::insert(timestamp, pose)`

Append directly to the claimed ring and return an `InsertStatus`. Serialize calls on the same writer. Reopen after `stale_handle`.

## Pose and cancellation

### `Pose::operator*(rhs)`

Compose poses, applying `rhs` before the left-hand transform.

### `Pose::inverse()`

Return a pose for the reverse frame direction.

### `Pose::interpolate(rhs, fraction)`

Interpolate translation and rotation toward `rhs`. Use a fraction from 0 to 1.

### `Pose::apply(point)`

Rotate and translate an XYZ point.

### `Pose::matrix()`

Return an Eigen 4×4 homogeneous matrix.

### `Pose::normalize()`

Validate finite pose values and normalize the rotation. Returns whether the pose was valid.

### `Cancellation::cancel()`

Signal a one-shot token and wake operations using it.

### `Cancellation::cancelled()`

Return whether the token was signalled.

### `Cancellation::word()`

Borrow the token's atomic notification word for a low-level futex wait.

### `Cancellation::descriptor()`

Borrow the token's event descriptor for a low-level Linux wait. The token owns the descriptor.

## Asynchronous request queue

### `AsyncWaiter(discovery_name)`

Create a queue for one discovery object. Most callers use `Buffer::asyncWaiter()`
to share the existing queue. Completions run on the wait thread, so hand off any
application callbacks before returning.

### `AsyncWaiter::supported()`

Return whether this process can use the native vector futex wait.

### `AsyncWaiter::nextId()`

Allocate a process-wide request ID.

### `AsyncWaiter::add(id, deadline, probe, completion)`

Register a lookup probe and completion with a monotonic deadline. A `false` return
or an empty completion result asks the caller to handle that request with its own
wait. `Probe` returns a `Buffer::LookupObservation`.

### `AsyncWaiter::erase(id)`

Remove a queued request. A completion already taken from the queue may still run.

### `AsyncWaiter::interrupt()`

Wake the queue so it rechecks requests after an external event such as buffer closure.

## Utilities

### `describe(status)`

Return a library-owned explanation of a `Status` value.

### `monotonic_now_ns()`

Read the current monotonic time as nanoseconds. Writers and readers must agree on
the timestamp source used for published poses.

### `ring_size(capacity)`

Return the logical ring size in bytes before page rounding. Use `valid_capacity`
to check that the requested capacity is supported.
