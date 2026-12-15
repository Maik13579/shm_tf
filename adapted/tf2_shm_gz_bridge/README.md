# tf2_shm_gz_bridge

Bridge one Gazebo Transport `gz.msgs.Pose_V` topic into dynamic TF rings.
This ROS 2 component uses the installed [ros_gz_bridge](https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_bridge)
conversion for `tf2_msgs/msg/TFMessage`. The Gazebo callback writes reserved
transforms through the [shared-memory broadcaster](../../tf2_shm_ros/README.md#broadcast-dynamic-transforms)
and optionally publishes the batch on `/tf`. No ROS TF subscription or timer
sits between the Gazebo callback and the direct writes.

Use this package in place of the Gazebo-to-ROS bridge rule for **dynamic TF**
on the selected topic. Keep the usual bridge for `/clock`, sensor messages,
commands and other topics. Keep fixed transforms on `/tf_static`.

## Example with a simulated vehicle

Gazebo's `diff_drive.sdf` example publishes the blue vehicle's TF on
`/model/vehicle_blue/tf`. Inspect the messages in your own simulation with

```bash
gz topic -e -t /model/vehicle_blue/tf -n 1
```

Look for `frame_id`, `child_frame_id` and a simulation timestamp in each
pose header. A world pose list without TF frame metadata cannot establish
the parent-child relationships. The bridge skips poses with empty or
identical frame IDs after conversion.

Save the following as `listener.yaml`. The listener maps **child to parent**.
Use the final ROS frame names produced by the upstream converter.

```yaml
tf2_shm_listener:
  ros__parameters:
    buffer:
      direct_writers:
        "vehicle_blue/chassis": "vehicle_blue/odom"
```

Run the listener and bridge in separate terminals.

```bash
ros2 run tf2_shm_ros tf2_shm_listener --ros-args --params-file listener.yaml
```

```bash
ros2 run tf2_shm_gz_bridge tf2_shm_gz_bridge --ros-args \
  -p gz.topic:=/model/vehicle_blue/tf -p ros.publish_dynamic:=false
```

With the simulation running, check the transform from another terminal.

```bash
ros2 tf2_shm lookup vehicle_blue/odom vehicle_blue/chassis --timeout 5
```

Use the same Gazebo Transport partition as the simulation. The listener and
bridge must share a ROS domain, shared-memory namespace, prefix and mount.
When replaying or resetting simulation time, bridge `/clock` and enable
`use_sim_time` on the listener so it can reset dynamic history on clock jumps.

## Startup parameters

| Parameter | Default | Purpose |
| --- | --- | --- |
| `gz.topic` | `/tf` | Gazebo Transport topic carrying dynamic pose arrays. |
| `ros.publish_dynamic` | `true` | Publish one ROS TF batch after trying all direct writes. Remap the ROS output with `-r /tf:=/robot/tf`. |
| `common.shm_namespace` | `default` | Listener's shared-memory namespace. |
| `common.shm_prefix` | `tf2_shm` | Listener's shared-memory name prefix. |

The component is `tf2_shm_gz_bridge::GzBridge`. Load a separately named
instance per Gazebo topic. Each reserved child must have exactly one writer.
If a controller or localization filter owns the base transform, leave that
transform out of the Gazebo feed.

A missing or busy ring does not prevent other transforms from being written.
With the ROS mirror enabled, unreserved transforms reach ordinary TF consumers
and the listener via ROS. In shared-memory-only mode unreserved transforms are
dropped with a throttled warning. Writers retry on subsequent messages after
a listener restart. Missed samples are not replayed.

## License

This adapter is licensed under [Apache-2.0](LICENSE). It links the installed
upstream conversion library and does not bundle upstream implementation files.
The package also installs an [unmodified copy](LICENSE.ros_gz_bridge) of the
[ros_gz 4.0.3 license](https://github.com/gazebosim/ros_gz/blob/ab9850aa8b406c99d67c3640c4ccfd26069363f7/LICENSE).
