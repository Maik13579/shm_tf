# Get started with ROS 2

[Install the ROS packages](install.md) and source the workspace in each
terminal. One listener on the host receives `/tf` and `/tf_static`. Your nodes
read the resulting history through a TF2-compatible buffer.

## Start a ROS 2 listener

The examples below use `map` as the target frame and `lidar` as the source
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

The output includes `translation_xyz 1.0 0.0 0.0`. The first argument is
the target frame, the second is the source. Keep the listener and publisher
running for the [C++](cpp.md) or [Python](python.md) example.

[Configure the listener](listener-configuration.md) when you need more history,
a different namespace, simulation time, or direct writers.

## Local or remote lookups?

Use a local buffer whenever your process can open the shared history. If a
node cannot access it, the [service client](../../tf2_shm_client/README.md)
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
across PCs, consider [keeping a local history on each PC](../distributed.md).

## Publish transforms

Existing TF publishers work as they are. For a fixed edge on a critical
path, [reserve a direct writer](../direct-writers.md#set-up-your-own-ros-broadcaster).
For new child IDs or changing parents, a local producer can
[send observations to a listener queue](listener-configuration.md#reserve-child-prefixes-for-queued-transforms).

[ROS 2 API reference](../api/README.md#ros-2) · [Two-PC example](../examples/README.md) · [RViz](../../tf2_shm_rviz/README.md)
