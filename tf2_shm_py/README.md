# tf2_shm_py

Use `tf2_shm.Buffer` to look up transforms as NumPy arrays without initializing ROS. Use `tf2_shm.ros.Buffer` when your application expects ROS messages, TF2 exceptions, or asynchronous lookups.

## Read a pose or matrix

```python
from tf2_shm import Buffer

with Buffer() as buffer:
    position, quaternion_xyzw = buffer.lookup_pose("map", "robot/lidar", timestamp_ns=0)
```

This returns the latest pose that maps `robot/lidar` into `map`. Pass a timestamp in nanoseconds for a historical pose, or call `lookup_matrix()` with the same arguments for a 4×4 matrix.

The buffer defaults to `ROS_DOMAIN_ID` (or zero) and the `default` shared-memory namespace. A ROS wrapper with a node uses the node’s domain. Set `domain_id` and `shm_namespace` explicitly when needed.

Matching buffers in one process share their local cache by default. Pass
`use_shared_backend=False` to either Python buffer class to give it its own
cache while reading the same transform history.

Frame handles and `prepare()` are optional optimizations for repeated lookups. Resolve new handles if the listener restarts.

## Return a ROS message

Import the optional wrapper for a `TransformStamped` and TF2 exceptions. The wrapper also exposes the native array APIs.

```python
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_shm.ros import Buffer

with Buffer(domain_id=7, shm_namespace="robot_a") as buffer:
    transform = buffer.lookup_transform(
        "map", "robot/lidar", Time(), timeout=Duration(seconds=0.1)
    )
    print(transform.header.frame_id, transform.child_frame_id)
```

Pass `return_timestamp=True` to `lookup_pose()` or `lookup_pose_full()` to include the resolved time in `(timestamp_ns, position, quaternion_xyzw)`. For inspection, `frame_topology()` lists current parent names, `buffer_info()` shows listener counts and memory use, and `frame_info(name)` opens just that frame’s history with the default lazy mapping.

`frame_topology(include_types=True)` returns `(parent, is_static)` for each frame.
`is_static` is `None` if the frame has no ring. This option reads registry metadata only.

The native client’s `lookup_transform()` returns a pose tuple, like `lookup_pose()`. The wrapper’s `lookup_transform()` returns the ROS message. [Native C++ library](../tf2_shm_core/README.md)

## API at a glance

| API                                                                              | Native `tf2_shm.Buffer`                           | ROS `tf2_shm.ros.Buffer`                     |
| -------------------------------------------------------------------------------- | ------------------------------------------------- | -------------------------------------------- |
| `lookup_transform`, `lookup_transform_full`                                      | Translation and quaternion arrays                 | `TransformStamped`                           |
| `can_transform`, `can_transform_full`                                            | Availability check                                | Same check with TF2-style arguments          |
| `buffer_info`, `frame_topology`, `frame_info`, `frame_chain`                     | Listener summary, graph, history, and lookup path | Same                                         |
| `wait_for_graph_change`                                                         | Wait for a new listener instance or graph revision | Same                                         |
| `watch_pose`                                                                     | Iterate over changes to the latest pose or time  | Same                                         |
| `lookup_pose`, `lookup_matrix` and their `_full` variants                        | NumPy pose or matrix                              | Same                                         |
| `lookup_matrices`, `transform_points` and their `_full` variants                 | NumPy batches                                     | Same                                         |
| `get_frame_id`, `preload`, `prepare`                                             | Frame handles and cached paths                    | Same                                         |
| `wait_for_transform_async`, `lookup_transform_async` and their two-time variants | —                                                 | ROS or asyncio future and `TransformStamped` |
| `transform`, `transform_full`                                                    | —                                                 | Apply registered TF2 message conversions     |
| `get_latest_common_time`, `all_frames_as_yaml`, `all_frames_as_string`           | —                                                 | Inspect time and frame information           |
| `lookupVelocityCore`, `lookupVelocityFullCore`                                   | —                                                 | Linear and angular velocity tuples           |

The ROS wrapper accepts `rclpy.time.Time` and `rclpy.duration.Duration`. Integer nanoseconds for timestamps and numeric seconds for timeouts also work. Both wrappers use elapsed time for wait deadlines, including when ROS simulation time is paused.

## Wait for a graph change

```python
from tf2_shm import Buffer

with Buffer() as buffer:
    version = buffer.wait_for_graph_change(timeout=2.0)
    if version is not None:
        changed = buffer.wait_for_graph_change(version, timeout=10.0)
        if changed is not None:
            print(buffer.frame_topology())
```

The returned version contains the listener instance ID and registry revision.
Omit it to get the first available graph. A timeout returns `None`. Listener
shutdown or buffer closure raises `TransformError`. To cancel a single wait
from another thread, pass `cancellation=Cancellation()` and call `cancel()`
on that same token.

## Wait asynchronously

The ROS wrapper supports `lookup_transform_async()`, `lookup_transform_full_async()`, and the corresponding `wait_for_transform_…` methods. They use ROS futures in an `rclpy` executor and asyncio futures in an asyncio loop. A pending wait uses the same futex notifications as native lookups.

```python
from tf2_shm.ros import Buffer


async def transform_when_ready():
    with Buffer(domain_id=7, shm_namespace="robot_a") as buffer:
        return await buffer.lookup_transform_async("map", "robot/lidar", 0, timeout=0.1)
```

The wrapper uses TF2’s standard message conversion registry for `transform()` and `transform_full()`. Import the usual TF2 conversions for your message type. It also exposes frame introspection and velocity queries from retained samples. Passing an existing node adds the optional `tf2_frames` service.

The listener owns the history. The wrapper rejects `set_transform()` and `set_transform_static()`, and `clear()` refreshes only the client’s caches. On systems with `futex_waitv()`, deferred requests use one native worker per shared backend and a Python delivery thread per buffer. The delivery thread hands results to the ROS executor or asyncio event loop. Direct ROS callbacks without an executor and requests that require the single-futex fallback use individual waits. Each buffer accepts up to 128 pending requests. Both `close()` and shutdown of the attached ROS context wake pending lookups. Ctrl+C interrupts a synchronous lookup on the Python main thread.

## Transform a scan at one reference time

Use the timestamps recorded by the sensor. This example transforms each point from the moving lidar frame at its own timestamp into the lidar’s coordinates at the end of the scan, through the fixed frame `map`.

```python
import numpy as np


def deskew(buffer, points, point_times_ns, scan_end_ns):
    return buffer.transform_points_full(
        target_frame="robot/lidar",
        target_time=scan_end_ns,
        source_frame="robot/lidar",
        points=np.ascontiguousarray(points, dtype=np.float64),
        timestamps_ns=np.ascontiguousarray(point_times_ns, dtype=np.int64),
        fixed_frame="map",
    )
```

Use one timestamp per row of the `(N, 3)` point array. Leave inputs unchanged until the call completes. Native waits and batch operations release the GIL. Sorted timestamps let successive points reuse interpolation intervals. `lookup_matrices()` and `lookup_matrices_full()` return `(N, 4, 4)` arrays when matrices are needed.
