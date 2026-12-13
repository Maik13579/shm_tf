# ROS 2 Python API

Import `Buffer`, `TransformBroadcaster`, and `BroadcastMode` from
`tf2_shm.ros` after installing the ROS Python package. See
[the ROS Python example](../ros-python.md). Native buffer operations remain available
as documented in the [native Python reference](python.md), with the TF2-style
methods below returning ROS types. Times can be supplied as `rclpy.time.Time`;
numeric timeouts are seconds, and `rclpy.duration.Duration` also works.

## Buffer

### `Buffer(cache_time=None, node=None, **options)`

Open a read-only TF2-compatible buffer. With a node, use its domain and context and expose `tf2_frames`. Accepts native buffer options. The listener sets history retention.

### `Buffer.lookup_transform(target_frame, source_frame, time, timeout=0.0)`

Return a `TransformStamped` mapping source into target. A zero time selects the latest common time. Raises a TF2 exception on failure.

### `Buffer.lookup_transform_core(target_frame, source_frame, time)`

Run the synchronous one-time lookup with no wait. Returns a `TransformStamped`.

### `Buffer.lookup_transform_full(target_frame, target_time, source_frame, source_time, fixed_frame, timeout=0.0)`

Return a `TransformStamped` through a fixed frame between the requested source and target times.

### `Buffer.lookup_transform_full_core(target_frame, target_time, source_frame, source_time, fixed_frame)`

Run the two-time lookup with no wait. Returns a `TransformStamped`.

### `Buffer.can_transform(target_frame, source_frame, time, timeout=0.0, return_debug_tuple=False)`

Return a boolean, or request `(success, reason)` for diagnostics.

### `Buffer.can_transform_core(target_frame, source_frame, time)`

Check immediately and return `(int(success), reason)`, with an empty reason on success.

### `Buffer.can_transform_full(target_frame, target_time, source_frame, source_time, fixed_frame, timeout=0.0, return_debug_tuple=False)`

Check availability for a two-time lookup. This is inherited from the native buffer and takes the same arguments.

### `Buffer.can_transform_full_core(target_frame, target_time, source_frame, source_time, fixed_frame)`

Check a two-time lookup immediately. Returns `(int(success), reason)`.

### `Buffer.wait_for_transform_async(target_frame, source_frame, time, timeout=None)`

Return an asyncio future inside an asyncio event loop, or a ROS future in other contexts. A `None` timeout sets no deadline. Cancel the future to release a pending request.

### `Buffer.lookup_transform_async(target_frame, source_frame, time, timeout=None)`

Await the one-time transform and return a `TransformStamped`. Lookup failures raise TF2 exceptions.

### `Buffer.wait_for_transform_full_async(target_frame, target_time, source_frame, source_time, fixed_frame, timeout=None)`

Return a cancellable future for a two-time lookup through `fixed_frame`.

### `Buffer.lookup_transform_full_async(target_frame, target_time, source_frame, source_time, fixed_frame, timeout=None)`

Await the two-time lookup and return a `TransformStamped`.

### `Buffer.transform(object_stamped, target_frame, timeout=0.0, new_type=None)`

Apply the registered TF2 conversion to a stamped ROS object. Import the conversion module for the input type. `new_type` requests a registered output conversion.

### `Buffer.transform_full(object_stamped, target_frame, target_time, fixed_frame, timeout=0.0, new_type=None)`

Apply a two-time transform using the object's header for source time and frame. The fixed frame connects the two times.

### `Buffer.get_latest_common_time(target_frame, source_frame)`

Return the latest common transform time as an `rclpy.time.Time`.

### `Buffer.lookupVelocityCore(tracking_frame, observation_frame, time, averaging_interval)`

Return linear and angular velocity vectors using the observation frame as reference.

### `Buffer.lookupVelocityFullCore(tracking_frame, observation_frame, reference_frame, reference_point, reference_point_frame, time, averaging_interval)`

Estimate velocities in the requested reference axes and at the requested point. Raises a TF2 exception on failure.

### `Buffer.all_frames_as_yaml()`

Return a YAML-compatible string with frame parents, time bounds, and estimated rates.

### `Buffer.all_frames_as_string()`

Return one readable line for each frame that has a parent.

### `Buffer._frameExists(name)`

Return whether the frame is registered.

### `Buffer._getFrameStrings()`

Return registered frame names for TF2 tooling.

### `Buffer._allFramesAsDot(time=None)`

Return the current frame graph in DOT format.

### `Buffer._chain(target_frame, target_time, source_frame, source_time, fixed_frame)`

Return the frame path for a two-time lookup. Raises a TF2 exception on failure.

### `Buffer.clear()`

Clear client-side cached mappings.

### `Buffer.time_jump_callback(time_jump)`

Clear the local cache when used as a clock-jump callback. The listener handles shared history resets.

### `Buffer.set_transform(transform, authority)`

Reject a write by raising `InvalidArgumentException`. Publish through a broadcaster or a writer.

### `Buffer.set_transform_static(transform, authority)`

Reject a write by raising `InvalidArgumentException`. Static poses enter the graph through the listener or a native graph writer.

### `Buffer.close()`

Wake pending waits and release the frame service if a node was supplied.

## TransformBroadcaster

### `TransformBroadcaster(node, qos=None, *, mode=BroadcastMode.SHM_THEN_TF, shm_namespace='default', shm_prefix='tf2_shm', domain_id=None)`

Construct a dynamic broadcaster. `SHM_ONLY` writes direct rings, `SHM_THEN_TF` writes then publishes, and `TF_THEN_SHM` publishes then writes. Configure [fixed direct edges](../direct-writers.md) in the listener.

### `TransformBroadcaster.sendTransform(transform_or_iterable)`

Send one transform or a collection using TF2-style behavior. Hybrid modes publish the original collection as one `/tf` message. `SHM_ONLY` raises after attempting the remaining entries when a direct write fails.

### `TransformBroadcaster.sendTransformBatch(transforms)`

Send an iterable and return one `BroadcastResult` per input in order. `status` is an `InsertStatus` or `None`, and `error` is a string that is empty on success. An ordinary ROS-only edge in hybrid mode returns `None` and an empty error. The rings publish independently, and an enabled ROS publisher sends the full batch in one message. An empty iterable does nothing. ROS publication errors propagate.
