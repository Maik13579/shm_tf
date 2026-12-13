# tf2_shm_ros_py

[Getting started with ROS 2 Python](../docs/ros-python.md)

## Broadcast dynamic transforms

`TransformBroadcaster(node, qos=None)` accepts the same stamped transform,
list, or iterable in `sendTransform()` as the stock Python broadcaster.
Configure direct edges in the listener before starting the producer.
[Listener configuration](../docs/listener-configuration.md#write-a-fixed-edge-directly)

```python
from tf2_shm_ros_py import BroadcastMode, TransformBroadcaster

broadcaster = TransformBroadcaster(
    node, shm_namespace="robot_a", mode=BroadcastMode.SHM_THEN_TF,
)
broadcaster.sendTransform(transform)
```

`SHM_THEN_TF` is the default. It writes configured edges directly before
publishing the original batch to ROS. `TF_THEN_SHM` reverses that order.
`SHM_ONLY` creates no ROS publisher and raises if a transform has no direct
edge available. Both mirroring modes send ordinary, unconfigured transforms
through ROS. Match the listener's namespace and prefix. The node's ROS
domain is used by default. These classes are also available through
`tf2_shm.ros`.

Use this package when Python code expects TF2-style methods, ROS time values,
or `geometry_msgs.msg.TransformStamped`. It reads history through the native
Python client. [Native Python API](../tf2_shm_py/README.md)

## Read a ROS transform

```python
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_shm_ros_py import Buffer

with Buffer(domain_id=7, shm_namespace="robot_a") as buffer:
    transform = buffer.lookup_transform(
        "map", "robot/lidar", Time(), timeout=Duration(seconds=0.1)
    )
    print(transform.header.frame_id, transform.child_frame_id)
```

`from tf2_shm.ros import Buffer` is also supported. With `Buffer(node=node)`,
the buffer uses the node's domain unless you pass an explicit domain,
can deliver asynchronous results through the executor, and exposes the
`tf2_frames` service. Wait deadlines measure elapsed time, including when
ROS simulation time is paused.

## API at a glance

| API                                                                         | Purpose                                           |
| --------------------------------------------------------------------------- | ------------------------------------------------- |
| `lookup_transform`, `lookup_transform_full`                                 | Get a ROS `TransformStamped` at one or two times. |
| `can_transform`, `can_transform_full`                                       | Check transform availability.                     |
| `wait_for_transform_async`, `lookup_transform_async`, and two-time variants | Wait using a ROS or asyncio future.               |
| `transform`, `transform_full`                                               | Apply registered TF2 message conversions.         |
| `get_latest_common_time`, `all_frames_as_yaml`, `all_frames_as_string`      | Inspect time and frame information.               |
| `lookupVelocityCore`, `lookupVelocityFullCore`                              | Estimate linear and angular velocity.             |

The wrapper also exposes the native NumPy, graph, and history methods.
Import the TF2 conversions for your message type before calling `transform()`.
The listener owns the history. `set_transform()` and `set_transform_static()`
reject writes, and `clear()` refreshes the client's caches.

## Wait asynchronously

```python
from tf2_shm_ros_py import Buffer


async def transform_when_ready():
    with Buffer(domain_id=7, shm_namespace="robot_a") as buffer:
        return await buffer.lookup_transform_async("map", "robot/lidar", 0, timeout=0.1)
```

With `futex_waitv()`, pending requests use a native worker per shared backend
and a delivery thread per buffer. The delivery thread hands results to an
`rclpy` executor or asyncio loop. Direct callbacks without an executor and
requests using the single-futex fallback use individual waits. Each buffer
accepts up to 128 pending requests. Closing a buffer or shutting down its
ROS context wakes pending lookups. Ctrl+C interrupts synchronous waits in
the Python main thread.
