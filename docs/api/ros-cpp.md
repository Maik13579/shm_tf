# ROS 2 C++ API

Use `shm_tf_ros::Buffer` from [`buffer.hpp`](../../shm_tf_ros/include/shm_tf_ros/buffer.hpp)
or `shm_tf_ros::TransformBroadcaster` from
[`transform_broadcaster.hpp`](../../shm_tf_ros/include/shm_tf_ros/transform_broadcaster.hpp).
Link `shm_tf_ros::shm_tf_ros`. See [the ROS C++ example](../ros/cpp.md).

The listener owns history retention. Lookups return target-from-source transforms.
Use `tf2::TimePointZero` or the corresponding zero `rclcpp::Time` for latest.

## Buffer

### `Buffer(options), Buffer(node, options), Buffer(clock, cache_time[, node, qos])`

Open a reader for a shared-memory namespace. A node supplies its domain ID, context shutdown, and an executor for deferred callbacks. The clock-shaped constructor accepts TF2-style arguments, with history retention controlled by the listener.

### `Buffer::lookupTransform(...)`

Pass `target, source, time[, timeout]` or `target, target_time, source, source_time, fixed[, timeout]`. Accepts TF2 or rclcpp time and duration types. Returns a `geometry_msgs::msg::TransformStamped` or throws the appropriate TF2 exception. A positive timeout can wait for data.

### `Buffer::canTransform(...)`

Use either lookup argument form with an optional timeout and `std::string *` diagnostic output. Returns whether the transform can be found.

### `Buffer::transform(...)`

Inherited TF2 helper that resolves and applies a transform to a registered stamped message type. Use the fixed-frame overload to transform between two times. Include the relevant TF2 conversion header for your message type.

### `Buffer::lookupVelocity(...)`

Return a `VelocityStamped` for a tracking frame relative to an observation frame. Pass a time and averaging interval. The full overload also supplies reference axes, the evaluation point, and the frame that expresses that point.

### `Buffer::waitForTransform(target, source, time, timeout, callback)`

Return a `tf2_ros::TransformStampedFuture`. Completion can be inline for a ready transform. Deferred completion uses the configured timer interface when available. The timeout uses a monotonic deadline. See the [MessageFilter example](../../shm_tf_ros/README.md#use-a-messagefilter).

### `Buffer::waitForTransform(target, target_time, source, source_time, fixed, timeout, callback)`

Wait for both legs of a two-time lookup through the fixed frame. One future,
deadline and cancellation handle cover the entire lookup. Both TF2 and rclcpp
time types are supported. Construct the buffer with a node to deliver deferred
callbacks on its executor. A ready result can invoke the callback inline.

### `Buffer::cancel(future)`

Cancel a pending transform wait and suppress its callback if delivery has not started.

### `Buffer::setCreateTimerInterface(timer)`

Set the ROS timer interface used to deliver deferred callbacks on the caller's executor.
A caller-supplied timer interface receives a separate timer for each deferred callback.

### `Buffer::addTransformableRequest(callback, target, source, time)`

Register a TF2-style transformability callback and return its request handle. A handle of 0 denotes an already available transform. The maximum handle value denotes an immediately failed request.

For a pending request, the callback receives `(handle, target, source, time, result)`.
Use `Buffer::TransformableResult::TransformAvailable` and
`Buffer::TransformableResult::TransformFailure` on all supported distributions.

### `Buffer::cancelTransformableRequest(handle)`

Cancel a pending request by handle.

### `Buffer::getAllFrameNames()`

Return the registered frame names.

### `Buffer::allFramesAsYAML(current_time = tf2::TimePointZero)`

Return YAML with parent names, retained time bounds, and estimated rates. A nonzero `current_time` adds transform delay for rings with samples.

### `Buffer::allFramesAsString()`

Return one human-readable line for each frame with a parent.

### `Buffer::_allFramesAsDot(current_time = tf2::TimePointZero)`

Return the current parent graph in DOT format for TF2 tooling.

### `Buffer::_frameExists(frame)`

Return whether a frame is registered.

### `Buffer::_getParent(frame, time, parent)`

Write a child's parent at the requested time and return whether it was resolved.

### `Buffer::_getFrameStrings(names)`

Replace the output vector with the registered frame names.

### `Buffer::_chainAsVector(target, target_time, source, source_time, fixed, output)`

Fill the ordered frame chain for a historical two-time lookup. Lookup failures throw a TF2 exception.

### `Buffer::_lookupFrameNumber(name)`

Resolve a TF2-compatible frame number. Unknown names yield 0.

### `Buffer::_validateFrameId(function, frame)`

Return a registered frame number or throw a TF2 exception for an invalid or unknown frame.

### `Buffer::_getLatestCommonTime(target, source, time, error)`

Find the latest common time using TF2 frame numbers. Writes `time` on success and returns a `tf2::TF2Error` code.

### `Buffer::getCacheLength()`

Return the longest currently retained time span across the observed rings.

### `Buffer::clear()`

Clear cached reader state. The writer continues to own the shared history.

### `Buffer::setTransform(transform, authority, is_static = false)`

Return `false`. To publish new transforms, use a broadcaster or a writer.

### `Buffer::setUsingDedicatedThread(value)`

Store the TF2 compatibility flag. It does not create a listener thread.

### `Buffer::isUsingDedicatedThread()`

Read the TF2 compatibility flag.

### `Buffer::native()`

Return the underlying read-only client for handles, observations, matrices, and native batches. See the [native C++ reference](cpp.md).

## CompatibleBuffer

Use [`shm_tf_ros::CompatibleBuffer`](../../shm_tf_ros/include/shm_tf_ros/compatible_buffer.hpp)
when a library requires a `tf2_ros::Buffer` or `tf2::BufferCore` reference or
pointer. Prefer `shm_tf_ros::Buffer` when you control the consumer. It also
provides direct access to frame metadata, velocity, and native operations.

### `CompatibleBuffer(node, options = {}, callback_group = {})`

Pass a regular or lifecycle node by reference. The adapter uses the node's
clock, context and domain, with the same namespace options as `Buffer`.
A ready callback can run inline. Deferred callbacks run on the node's executor
in the supplied group or the default group. Spin that group to deliver them.
In a mutually exclusive group, up to 32 ready callbacks can share one timer.
The first ready callback schedules the timer immediately. Reentrant groups use
separate timers so the executor can run callbacks concurrently.

```cpp
#include <shm_tf_ros/compatible_buffer.hpp>

shm_tf_ros::BufferOptions options;
options.shm_namespace = "robot_a";
auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
std::shared_ptr<tf2_ros::Buffer> buffer =
  std::make_shared<shm_tf_ros::CompatibleBuffer>(*node, options, group);
```

### `CompatibleBuffer(clock, options = {})`

Use the default ROS context. Without a timer interface, deferred callbacks
can run on a background thread. For executor delivery, use the node constructor
or call `setCreateTimerInterface(timer)` **on the adapter** before passing it
to the library. The setter on `tf2_ros::Buffer` is non-virtual and only
configures the stock buffer.

### Which calls use shared memory?

- Simple and two-time `lookupTransform()` and `canTransform()`, with or without
  timeouts, use the shared history. This includes `transform()` and
  `laser_geometry` calls that use these lookups.
- `waitForTransform()` and `cancel()` support the stock `tf2_ros::MessageFilter`.
  Timeouts use the same monotonic deadlines as the direct reader.
- `getAllFrameNames()` reads the shared graph. `clear()` invalidates the
  process-local reader cache and leaves the listener's history intact.
- `isUsingDedicatedThread()` returns true because the separate listener can
  supply transforms while the caller waits. The adapter creates no local TF
  subscriptions or listener thread.

**Limitations.** The application must let you supply the buffer. Creating
the adapter does not replace buffers constructed internally by other nodes.
Never attach a `tf2_ros::TransformListener` to it. Non-virtual calls through
stock types, including `setTransform()`, `_getFrameStrings()`, `_getParent()`,
`allFramesAsYAML()` and `lookupVelocity()`,
operate on TF2's own local state. Shared lookups never fall back to that state.

## TransformBroadcaster

### `TransformBroadcaster(node[, qos, publisher_options, options])`

Construct a dynamic broadcaster. You can also pass node interfaces. Use `BroadcasterOptions` to select the shared namespace and `shm_only`, `shm_then_tf` (default), or `tf_then_shm`. Set up its [fixed direct edges](../direct-writers.md) in the listener first.

### `TransformBroadcaster::sendTransform(transform_or_vector)`

Write one or several updates to configured direct rings. In hybrid modes the original input is published as a single `/tf` message in the configured order. In `shm_only`, a failed direct write throws after the remaining entries are attempted.

### `TransformBroadcaster::sendTransformBatch(transforms)`

Send a vector and return a `BroadcastResult` per input. `status` is optional and `error` is empty on success. A hybrid ROS-only edge has neither a direct status nor an error. Each ring is written independently, and hybrid ROS publication still uses one message. A ROS publish failure can throw. An empty vector returns an empty result without publishing.

## Listener

### `Listener(node_options)`

Construct the standalone listener or load it as an rclcpp component. Each `/tf` or `/tf_static` message commits any topology changes in one revision. Configure history, topics, and direct edges in [listener configuration](../ros/listener-configuration.md).
