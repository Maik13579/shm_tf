# Native Rust API

[Build and run the example](../native/rust.md). Import the public types
from `tf2_shm`. All timestamps are signed nanoseconds. Timeouts use
`std::time::Duration` on a monotonic clock. Use `Duration::ZERO` for one
immediate attempt. Frame names and configuration strings must be free of
interior NUL bytes.

`Result<T>` returns a value or `Error`. Match constants such as
`Error::FUTURE`, `Error::TIMEOUT` and `Error::STALE_HANDLE` or display the
error as text. `error.0` is the [C status code](c.md). Handles release their
resources on drop. A buffer can be shared through `Arc`. Writer mutations
require exclusive access.

## Lookups

### `Namespace::new(name)`

Select a shared graph. The default name is `default`, the prefix is
`tf2_shm`, and the domain comes from `ROS_DOMAIN_ID` or zero. Set
`domain_id: Some(0)` to override the environment.

### `Buffer::open(&namespace)`

Create a reader. The owner can start later.

### `Buffer::with_options(&options)`

Use `BufferOptions` to set the namespace, eager mapping, page prefaulting,
retry and depth limits, recent sample count (`Some(0)` disables the scan), private cache or single-futex
fallback. Start with `BufferOptions::default()`.

### `Query::new(target, source, time_ns)`

Describe a source-to-target transform. Zero selects the latest common time.

### `query.via(fixed, target_time_ns)`

Keep the original source time and set a separate target time. For example,
to express an old lidar observation in the current base frame via odometry,
use `Query::new("base_link", "lidar", scan_ns).via("odom", now_ns)`.

### `buffer.lookup(query, timeout)`

Return the pose. A two-time query carries the target leg's timestamp.

### `buffer.lookup_with_cancel(query, timeout, Some(&token))`

Allow another thread to interrupt a blocking lookup with a `Cancellation`.

### `buffer.can_transform(query, timeout)`

Return `Ok(())` when available. An error retains the lookup failure reason.

### `buffer.lookup_matrix(query, timeout)`

Return a `Matrix` with `timestamp_ns` and 16 row-major `values`.

### `buffer.lookup_velocity(tracking, observation, reference, (point, point_frame), time_ns, interval)`

Estimate linear and angular velocity from retained history. Give the
reference point as an XYZ array and the frame it is expressed in.
The interval controls the averaging window.

## Repeated queries and batches

### `buffer.frame(name)`

Resolve a reusable `Frame`. Its `id()` is scoped to its `generation()`.
Resolve names again after the graph owner restarts.

### `buffer.parent(child, time_ns)`

Resolve a parent from retained history. Missing parents return an error.

### `buffer.preload(frame)`

Map one frame's storage before entering a time-sensitive loop.

### `buffer.prepare(target, source)`

Warm the latest path between two resolved frames.

### `Path::new(target, source)`

Build a reusable handle path. This avoids converting frame names on each lookup.

### `path.via(fixed, target_time_ns)`

Use a fixed frame handle and a common target time for all source times.

### `buffer.lookup_handles(path, time_ns, timeout)`

Return one pose without resolving names again.

### `buffer.lookup_matrices(path, &times)`

Return one row-major `[f64; 16]` per timestamp in input order. Both batch
methods return `BatchError { error, completed }` on failure. The completed
vector contains only the successful prefix.

### `buffer.transform_points(path, &times, &points)`

Pass one `[f64; 3]` point per source timestamp. The method checks the slice
lengths before calling C. Both batch methods run without waiting.

## Inspection

### `buffer.info()`

Read the graph version, frame counts, limits and storage totals.

### `buffer.incompatible_abi()`

Get the observed incompatible registry ABI, if present. Other inspection
errors propagate normally.

### `buffer.discovery_name()`

Borrow the discovery object's name as a C string.

### `buffer.topology()`

Copy the registered frames and their current parent IDs and storage metadata.

### `buffer.frame_history(name)`

Read a frame's parent name, storage information and history counters.

### `buffer.frame_histories()`

Read the histories for the entire graph. The core returns an empty list
when no snapshot is available.

### `buffer.frame_chain(query)`

Return the frame names traversed by a query.

### `buffer.inspect_lookup(target, source, time_ns)`

Check `inspection.result` for the lookup outcome. Failure details can include
an unknown frame, the blocked child, its parent and available time range.

### `buffer.clear_cache()`

Discard cached mappings. The next lookup reattaches as needed.

## Waiting and shutdown

### `buffer.wait_for_graph_change(since, timeout, cancel)`

Start with `GraphVersion::default()` or `buffer.info()?.version`. Pass the
returned version on the next call. Use `None` or `Some(&token)` for cancellation.

### `buffer.wait_for_transform_change(target, source, previous, timeout, cancel)`

Start with `None` for the first pose. Pass `Some(last_pose)` to wait for a change.

### `Cancellation::new()`

Create a one-shot token. Its borrowed event descriptor implements `AsFd`.

### `token.cancel()`

Wake all waits that share the token. Repeated cancellation is harmless.

### `token.cancelled()`

Check whether the token has been signalled.

### `buffer.lookup_async(query, timeout)`

Start a lookup and return an owned `Request`. Register its `AsFd` descriptor
for readability with an event loop. Leave the descriptor open and unread.
The C library uses the core's shared worker where available and a waiting
thread per pending request on fallback.

### `request.try_result()`

Get `None` while pending or `Some(Result<Pose>)` after completion. The
result can be read repeatedly, including after dropping the buffer.

### `request.cancel()`

Finish a pending request with `Error::CANCELLED`. An existing result wins.
Dropping the request also cancels it and joins any fallback thread.

### `buffer.stop()`

Interrupt pending waits on this reader. Dropping the buffer also stops it.

## Graph owner

### `GraphWriter::open(&namespace)`

Own one graph. Only one owner can hold a namespace at a time.

### `GraphWriter::with_options(&options)`

Set `WriterOptions` limits, lease, memory budget, child capacities and
preallocation. Use `DirectEdge` for fixed reservations and `TransformQueue`
for named queues with child prefixes, capacity and optional child limits.

### `Update::new(parent, child, pose)`

Construct a dynamic update using the pose timestamp.

### `Update::fixed(parent, child, pose)`

Construct a static update. Its timestamp is ignored.

### `owner.insert(update)`

Write one transform and report any rejection as an error.

### `owner.insert_batch(&updates)`

Return one `Insertion` per row. Check each `status`, even when the batch
call succeeds. Each row also reports `topology_changed` and `previous_ns`.

### `owner.is_delegated(child)`

Check whether a direct ring or queue owns this child.

### `owner.graph()`

Snapshot the instance name, ABI, revision and frame descriptors.

### `owner.stats()`

Read overall insert, rejection and storage counters.

### `owner.frame_stats(id)`

Read retained history and wake counts for a numeric frame ID.

### `owner.queue_stats(name)`

Read counters for a single queue.

### `owner.queues()`

Read all queue names and counters in name order.

### `owner.heartbeat()`

Renew the lease regularly, including while idle. The default lease is three seconds.

### `owner.reset()`

Clear dynamic history and advance the clock epoch. Static poses remain.

### `owner.stop()`

Consume the handle, stop the owner and release the namespace.

## External writers

### `DirectRingWriter::open(&namespace, parent, child)`

Claim one preconfigured [fixed edge](../direct-writers.md).

### `direct.insert(pose)`

Write a dynamic sample straight to that ring.

### `TransformWriter::open(&namespace, name)`

Claim a [named input queue](../transform-writers.md).

### `writer.try_enqueue(update)`

Submit one static or dynamic sample. Success confirms enqueueing only.
`Error::QUEUE_FULL` indicates backpressure.

### `writer.try_enqueue_batch(&updates)`

Submit a batch together. The owner independently validates each entry.

### `QueueMonitor::open(&namespace, instance, name, capacity)`

Attach to the queue using `buffer.info()?.version.instance` and the configured capacity.

### `monitor.observe()`

Capture the current publication counter.

### `monitor.wait(observed, timeout)`

Wait for a changed counter. A single notification can cover several writes.

## Static models

Enable the [model feature](../model-loaders.md#rust) for these operations.

### `Model::new()`

Create an empty set of fixed transforms.

### `Model::supports(format)`

Check the formats compiled into the native library.

### `model.load_file(path, prefix)`

Merge a file. Use an empty prefix to leave frame names unchanged.

### `model.load_string(text, format, prefix)`

Parse and merge a description in memory.

### `model.add(parent, child, pose)`

Add or replace a fixed edge by child name.

### `model.merge(&other)`

Apply a second model as overrides.

### `model.transforms()`

Inspect fixed updates. Their frame names borrow the model.

### `model.apply(&mut owner)`

Validate against the graph and insert the model as one batch.

## Pose math and utilities

`Pose::default()` is identity. Translation uses metres and rotation uses
unit quaternions in XYZW order. Pose operations return a `Result`.

- `pose.normalized()` validates finite values and normalizes a near-unit quaternion.
- `pose.inverse()` reverses the transformation.
- `pose.compose(rhs)` applies the right pose first and keeps the left timestamp.
- `pose.interpolate(rhs, fraction)` interpolates pose and timestamp for fractions from zero to one.
- `pose.apply(point)` transforms an XYZ array.
- `pose.matrix()` returns a timestamped row-major matrix.
- `ring_size_bytes(capacity)` computes the unrounded allocation for a valid ring.
- `monotonic_now_ns()` reads the local monotonic clock.
- `registry_abi_version()` returns the expected registry ABI.
- `futex_waitv_supported()` checks native vector-wait support.
