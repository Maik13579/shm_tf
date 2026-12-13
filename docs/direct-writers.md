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
listener’s `/dev/shm`, and always uses the same parent and child frame names.
The pose can change on every update. Run the producer as the same user as the
listener so it can open the ring for writing. Keep using ordinary `/tf` for
children that can change parents and `/tf_static` for static transforms.

The listener still owns the graph and creates the reserved rings. Each ring
can have one active direct writer. Reserve an edge only after configuring its
producer to write directly. The listener ignores `/tf` for reserved children,
even if their direct writer is offline, so their shared history then stops
updating.

## Set up the producer

1. List your selected edges at listener startup. `buffer.direct_writers` maps
   each child frame to its parent. [Listener YAML example](listener-configuration.md#write-a-fixed-edge-directly)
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
simulation time when enabled. Without ROS, configure the same fixed edge in
the native graph writer and open a direct ring writer in the producer. Reopen
the native writer handle after the graph owner restarts.
[Native C](standalone-c.md#write-one-configured-edge) · [Native C++](standalone-cpp.md#write-one-configured-edge) · [Native Python](standalone-python.md#write-one-configured-edge)
