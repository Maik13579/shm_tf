# tf2_shm_py

[Getting started with native Python](../docs/standalone-python.md)

Use `tf2_shm.Buffer` to look up transforms as NumPy arrays and `tf2_shm.GraphWriter`
to publish them. Both work without ROS. [Standalone installation and examples](../docs/standalone-python.md)

For ROS messages, TF2 exceptions, and async lookups through an executor, use
the [ROS Python wrapper](../tf2_shm_ros_py/README.md).

## Read a pose or matrix

```python
from tf2_shm import Buffer

with Buffer() as buffer:
    position, quaternion_xyzw = buffer.lookup_pose("map", "robot/lidar", timestamp_ns=0)
```

This returns the latest pose that maps `robot/lidar` into `map`. Pass a timestamp in nanoseconds for a historical pose, or call `lookup_matrix()` with the same arguments for a 4×4 matrix.

Writers and readers default to `ROS_DOMAIN_ID` (or zero) and the `default`
shared-memory namespace. Set `domain_id` and `shm_namespace` explicitly when needed.

Matching buffers in one process share their local cache by default. Pass
`use_shared_backend=False` to give the reader its own
cache while reading the same transform history.

Frame handles and `prepare()` are optional optimizations for repeated lookups. Resolve new handles if the listener restarts.

Pass `return_timestamp=True` to `lookup_pose()` or `lookup_pose_full()` to include the resolved time in `(timestamp_ns, position, quaternion_xyzw)`. For inspection, `frame_topology()` lists current parent names, `buffer_info()` shows listener counts and memory use, and `frame_info(name)` opens just that frame’s history with the default lazy mapping.

`frame_topology(include_types=True)` returns `(parent, is_static)` for each frame.
`is_static` is `None` if the frame has no ring. This option reads registry metadata only.

## API at a glance

| API                                                               | Purpose                                         |
| ----------------------------------------------------------------- | ----------------------------------------------- |
| `lookup_transform`, `lookup_pose`, `lookup_matrix`, and `_full`     | Read a pose or matrix at one or two times.      |
| `can_transform`, `can_transform_full`                             | Check availability.                             |
| `buffer_info`, `frame_topology`, `frame_info`, `frame_chain`         | Inspect the writer, graph, history, or path.    |
| `wait_for_graph_change`, `watch_pose`                               | Wait for topology or transform changes.        |
| `lookup_matrices`, `transform_points`, and `_full`                  | Read matrices or transform points in batches.  |
| `get_frame_id`, `preload`, `prepare`                                | Resolve frame handles or cache a path.          |
| `GraphWriter.insert`, `heartbeat`, `reset`, `close`                 | Publish transforms and manage writer lifetime. |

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

Ctrl+C interrupts synchronous waits in the Python main thread. Blocking waits
check for pending Python signals between sleep intervals of up to 200 ms.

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
