# Getting started with ROS 2 and Python

[Install the ROS packages](install.md#ros-2) and [start the demo listener and
publisher](getting-started.md#start-a-ros-2-listener). Use `tf2_shm.ros.Buffer`
when you want TF2-style methods that accept ROS timestamps and return
`geometry_msgs.msg.TransformStamped`.

## Look up a transform

Save this as `lookup.py` and run `python3 lookup.py` in a terminal where you
sourced the workspace.

```python
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_shm.ros import Buffer

with Buffer() as buffer:
    transform = buffer.lookup_transform(
        'map', 'lidar', Time(), timeout=Duration(seconds=2),
    )
    t = transform.transform.translation
    print(t.x, t.y, t.z)
```

The demo prints `1.0 0.0 0.0`. `Time()` requests the latest transform. For a
sensor message, use `Time.from_msg(message.header.stamp)` to look up the pose
at capture time. The two-second timeout lets the lookup wait for the data.
The example can read shared memory without initializing a ROS context.

## Wait asynchronously

Use `lookup_transform_async()` inside a coroutine to let other work run while
the transform is pending. This example runs with `asyncio`.

```python
import asyncio

from rclpy.time import Time
from tf2_shm.ros import Buffer


async def main():
    with Buffer() as buffer:
        transform = await buffer.lookup_transform_async(
            'map', 'lidar', Time(), timeout=2.0,
        )
        print(transform.transform.translation.x)


asyncio.run(main())
```

Inside an `rclpy` node, construct the buffer with `Buffer(node=node)` and let
its executor deliver deferred results. [Python ROS API](../tf2_shm_ros_py/README.md)
