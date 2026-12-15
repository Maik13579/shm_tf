# tf2_shm_robot_state_publisher

This package uses the official ROS 2 Rolling Robot State Publisher
implementation. For every joint-state update accepted by its timestamp and
frequency checks, it writes the computed movable transforms directly to their
shared-memory rings before sending the same batch on `/tf`. Both outputs use
the measurement timestamp. Fixed transforms use the standard transient-local
`/tf_static` broadcaster. [Official Robot State Publisher](https://github.com/ros/robot_state_publisher)

## Generate listener configuration

Use the same expanded URDF and frame prefix for the listener configuration and
the publisher. The generator writes a ROS parameter file to stdout with one
`buffer.direct_writers` entry per movable child frame, including mimic joints.
Inline comments show the joint name, type, and source joint for mimics.

```bash
ros2 run tf2_shm_robot_state_publisher generate_direct_writers robot.urdf \
  --frame-prefix arm/ > direct-writers.yaml

ros2 run tf2_shm_ros tf2_shm_listener --ros-args --params-file direct-writers.yaml
```

For a namespaced or renamed listener, pass its fully qualified name with
`--listener-node`. Use the generated file as an additional
`--params-file` if you already have listener settings. The entries map **child
frame to parent frame**, so the names must also match any configured capacities.

## Launch the publisher

Replace the existing robot state publisher action in your launch file:

```python
Node(
    package="tf2_shm_robot_state_publisher",
    executable="tf2_shm_robot_state_publisher",
    parameters=[{"robot_description": robot_description, "frame_prefix": "arm/"}],
)
```

The component is `tf2_shm_robot_state_publisher::RobotStatePublisher`. It
subscribes to the usual relative `joint_states` topic, where multiple drivers
can send partial updates.

| Parameter | Default | Behavior |
| --- | --- | --- |
| `robot_description` | Required in parameter mode | Expanded URDF XML. A parameter update reloads the model. |
| `use_robot_description_topic` | `false` | Receive the expanded URDF on the transient-local `robot_description` topic. |
| `frame_prefix` | Empty | Prepended to each TF frame name. |
| `common.shm_namespace` | `default` | Shared-memory namespace. Match the listener. |
| `common.shm_prefix` | `tf2_shm` | Shared-memory name prefix. Match the listener. |
| `ros.publish_dynamic` | `true` | Publish an optional `/tf` mirror. |
| `publish_frequency` | `20.0` | Rolling's timestamp-based publication limit in Hz, applied to both outputs. Must be greater than zero and at most 1,000. |
| `ignore_timestamp` | `false` | Bypass the publisher's timestamp gate. Shared-memory rings still enforce their timestamp ordering. |
| `ros.publish_static` | `true` | Publish fixed joints on `/tf_static`. Keep enabled when this node provides the fixed edges to the listener. |
| `ros.publish_description` | `true` | Publish the description on the transient-local `robot_description` topic. |

Start the listener first so it can reserve the rings. The publisher claims each
ring on the first update for that joint and retries if the listener starts late
or restarts. When a URDF reload or frame-prefix change alters reserved parent
or child names, regenerate the reservations and restart the listener with the
new configuration. The listener relies on direct writes for reserved children.

## Upstream attribution

The adapted publisher source and header come from Rolling revision
`a46d8b32cccf5eec16b2a0877af30d79a931cfca`. Both files mark the tf2_shm
changes at the top and retain the original BSD 3-Clause copyright and license
notice. The upstream implementation is copyright (c) 2008, Willow Garage, Inc.
The shared-memory adapter and YAML generator use Apache-2.0. Both license texts
are installed with the package.
[Pinned upstream source](https://github.com/ros/robot_state_publisher/tree/a46d8b32cccf5eec16b2a0877af30d79a931cfca) · [Upstream license copy](LICENSE.robot_state_publisher) · [Apache-2.0 license](LICENSE)
