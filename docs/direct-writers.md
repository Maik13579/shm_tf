# Direct writers

Use a direct writer to reduce the time between a producer computing a
transform and local readers seeing it. For example, AMCL can write
`map → odom` directly, and a base controller that owns `odom → base_link` can
do the same for odometry. Each child frame has its own ring in the shared history.

```text
Via ROS TF     Producer → /tf → listener callback → shared ring → reader
Direct write   Producer → shared ring → reader
```

A direct write removes ROS message transport and listener callback scheduling
from the path to shared-memory readers. A reader waiting for the transform
can wake as soon as the sample is committed. The same lookup API reads both
kinds of rings.

## Choose which transforms to write directly

Start with transforms whose delivery latency matters to your application.
Reserve a dynamic edge when its producer runs on the same host, shares the
graph owner’s `/dev/shm`, and always uses the same parent and child frame names.
The pose can change on every update. Run the producer as the same user as the
owner so it can open the ring for writing. For changing parents or new
children, use a [transform writer](transform-writers.md) or publish on `/tf`.

The graph owner reserves the ring at startup. Each ring can have one
active direct writer.

## Native producers

For the [native server](../tf2_shm_server/README.md), reserve the edge in
the server YAML. The child is the key and its fixed parent is the value.

```yaml
buffer:
  direct_writers:
    base_link: odom
```

With an embedded owner, pass the same mapping to `GraphWriter`. Open a
`DirectRingWriter` in the producer and reuse it across samples. Reopen it
after an owner restart. See [C](native/c.md#write-one-configured-edge),
[C++](native/cpp.md#write-one-configured-edge),
[Rust](native/rust.md#write-one-configured-edge) or
[Python](native/python.md#write-one-configured-edge).

## ROS 2 producers

Reserve an edge only after configuring its producer to write directly.
The listener ignores `/tf` for reserved children. Their shared history stops
updating when the direct writer goes offline.

| Where the transform comes from | How to write it |
| --- | --- |
| Your own node already calls `sendTransform()` | Use the [C++](../tf2_shm_ros/README.md#broadcast-dynamic-transforms) or [Python](../tf2_shm_ros_py/README.md#broadcast-dynamic-transforms) broadcaster. |
| A node publishes odometry, a pose or a transform message | Use a [bridge component](../tf2_shm_bridge/README.md#bridge-a-ros-topic) or its [C++ writer](../tf2_shm_bridge/README.md#write-from-c). |
| Mobile base odometry | Select an [adapted ros2_control controller](../adapted/tf2_shm_controllers/README.md). |
| A local or global EKF or UKF | Run the [adapted robot_localization filter](../adapted/tf2_shm_robot_localization/README.md). |
| Movable joints in a URDF | Use the [adapted robot state publisher and YAML generator](../adapted/tf2_shm_robot_state_publisher/README.md). |
| Gazebo pose arrays | Use the [Gazebo bridge](../adapted/tf2_shm_gz_bridge/README.md). |
| A producer on another PC | Let the [relay](distributed.md) claim the imported ring. |

A topic bridge still waits for the input message. Writing inside the controller
or filter avoids that extra hop. Choose one writer for each child. For example,
when an EKF produces filtered odometry, feed it wheel odometry and let only
the EKF write `odom → base_link`. [Example with a controller and global EKF](examples/README.md)

## Set up your own ROS broadcaster

1. List your selected edges at listener startup. `buffer.direct_writers` maps
   each child frame to its parent. [Listener YAML example](ros/listener-configuration.md#write-a-fixed-edge-directly)
2. Use the `tf2_shm` broadcaster in the producer and match the listener’s
   domain, shared-memory prefix, and namespace. Continue passing stamped
   transforms to `sendTransform()`. [ROS 2 C++](../tf2_shm_ros/README.md#broadcast-dynamic-transforms) · [ROS 2 Python](../tf2_shm_ros_py/README.md#broadcast-dynamic-transforms)

To try this with an existing AMCL binary, use the experimental broadcaster
shim from `tf2_shm_preload`. [AMCL example](../tf2_shm_preload/README.md#c-broadcaster-preload)

The broadcaster defaults to `shm_then_tf`. It appends to shared memory first
and publishes the original message on `/tf`, so standard TF2 consumers still
receive it. `tf_then_shm` publishes to ROS first. `shm_only` skips ROS
publication for deployments where all consumers of those edges read shared
memory.

Use timestamps from the same clock as the rest of the TF tree, including
simulation time when enabled.
