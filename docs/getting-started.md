# Getting started

[Build and install](install.md), then pick a tutorial below or see the [API reference](api/README.md).

| With ROS 2 | Without ROS |
| --- | --- |
| [C++](ros-cpp.md) | [C++](standalone-cpp.md) |
| [Python](ros-python.md) | [Python](standalone-python.md) |
| | [C](standalone-c.md) |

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
