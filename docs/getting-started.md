# Getting started

[Build and install](install.md), then pick a tutorial below or see the [API reference](api/README.md).

| With ROS 2 | Without ROS |
| --- | --- |
| [C++](ros-cpp.md) | [C++](standalone-cpp.md) |
| [Python](ros-python.md) | [Python](standalone-python.md) |
| | [C](standalone-c.md) |

## Local or remote lookups?

Use a local buffer whenever your process can open the shared history. If a
node cannot access it, the [service client](../tf2_shm_client/README.md)
provides the same basic lookups through a ROS executor.

| Behavior | Local ROS buffer | Service client |
| --- | --- | --- |
| Blocking lookup | Reads memory directly, no executor required. | Needs an executor thread free to deliver replies. |
| Zero timeout | Checks the local history once. | Checks once at the provider. The round trip still takes time. |
| Deferred result | C++ may complete inline. A node-backed buffer delivers deferred callbacks on its executor. Python also supports asyncio. | The client executor processes responses. Use the async API inside callbacks. |
| Cancellation | Stops the local wait. | Stops local delivery. A deferred provider request can remain pending until its deadline. |

Both use elapsed steady time for wait deadlines, even if simulation time
pauses. The provider defaults to a maximum wait of five seconds. The client
allows another two seconds for transport and scheduling. For frequent lookups
across PCs, consider [keeping a local history on each PC](distributed.md).

## Start a ROS 2 listener

The ROS examples below use `map` as the target frame and `lidar` as the source
frame. Start the listener in one terminal.

```bash
ros2 run tf2_shm_ros tf2_shm_listener
```

In another terminal, publish a static transform that puts the lidar one metre
along the map frame’s X axis. If your robot already publishes TF, you can use
its frame names and skip the example publisher.

```bash
ros2 run tf2_ros static_transform_publisher --x 1 --frame-id map --child-frame-id lidar
```

Keep both processes running while you try a client. Use the same `ROS_DOMAIN_ID`
in every terminal. The listener and clients need access to the same `/dev/shm`.
You can check the result with the CLI from a third terminal.

```bash
ros2 tf2_shm lookup map lidar --timeout 2
```

[Configure the listener](listener-configuration.md) when you need more history,
a different namespace, simulation time, or direct writers.
