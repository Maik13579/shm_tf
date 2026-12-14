# tf2_shm_controllers

These [ros2_control](https://control.ros.org/) plugins write the mobile base
transform directly into a shared-memory ring during the controller update.
They subclass the installed [ros2_controllers](https://github.com/ros-controls/ros2_controllers)
plugins. Upstream still computes odometry, applies command limits, controls
the wheels and publishes its usual ROS topics.

## Use an existing controller configuration

Change the plugin type in your controller manager YAML. Keep the controller
name, joint names, kinematics and other parameters. For example, replace
`mecanum_drive_controller/MecanumDriveController` with
`tf2_shm_controllers/MecanumDriveController`.

```yaml
controller_manager:
  ros__parameters:
    base_controller:
      type: tf2_shm_controllers/MecanumDriveController

base_controller:
  ros__parameters:
    # Keep your existing wheel and kinematics parameters here.
    odom_frame_id: odom
    base_frame_id: base_link
    enable_odom_tf: true
    common:
      shm_namespace: default
      shm_prefix: tf2_shm
```

Reserve the child frame in the listener configuration before starting it.
Use the final frame names, including any prefixes applied by the controller.

```yaml
tf2_shm_listener:
  ros__parameters:
    buffer:
      direct_writers:
        base_link: odom  # child: parent
```

The controller uses its node's ROS domain. Match the listener's
`common.shm_namespace` and `common.shm_prefix`. The plugin reads these at
activation. Set `enable_odom_tf: false` to disable upstream ROS TF output
while keeping the direct write and the regular odometry topic.

Only use a direct writer if this controller owns the transform. If a
localization filter publishes the authoritative transform, leave that
edge to the filter. The listener ignores ROS TF updates for reserved children.
See [direct writers](https://github.com/Maik13579/tf2_shm/blob/main/docs/direct-writers.md).

## Plugins

| Upstream package | Plugin type |
| --- | --- |
| `ackermann_steering_controller` | `tf2_shm_controllers/AckermannSteeringController` |
| `bicycle_steering_controller` | `tf2_shm_controllers/BicycleSteeringController` |
| `diff_drive_controller` | `tf2_shm_controllers/DiffDriveController` |
| `mecanum_drive_controller` | `tf2_shm_controllers/MecanumDriveController` |
| `omni_wheel_drive_controller` | `tf2_shm_controllers/OmniWheelDriveController` |
| `tricycle_steering_controller` | `tf2_shm_controllers/TricycleSteeringController` |

With ros2_control 2.x, the upstream omni-wheel controller is unavailable
and differential drive uses the older `update()` callback. The other
plugins use `update_and_write_commands()`. The standalone
`tricycle_controller` is separate from `tricycle_steering_controller`
and has no wrapper here.

## How it works

The wrapper calls the original update first and returns its result unchanged.
On success it reads the pose and timestamp from the controller's local
odometry message when its stamp changes. It calls `DirectRingWriter::insert()`
in the same update, without a subscription, executor callback or DDS hop.
The ring stores only the transform. Twist and covariance remain on the ROS
odometry topic.

Some differential-drive versions limit ROS publications. If the estimator
moves between publications, the wrapper writes that new pose with the update
time. An unchanged message and unchanged pose produce no extra sample. With
ros2_control 2.x the wrapper reads the estimator and uses the update time
because the realtime publisher owns the message buffer.

Activation claims the ring. If the listener is missing, the edge is unreserved,
or another writer holds the claim, control continues and the plugin warns.
A wall timer retries every 250 ms, including after a listener restart.
The timer never publishes poses. Samples missed while disconnected are
dropped. Deactivation releases the claim.

The wrapper uses protected controller members. Rebuild and test against
matching controller headers and libraries after upgrading ros2_control.

## License

This package is licensed under [Apache 2.0](LICENSE). It links to the
separately installed [upstream controllers](https://github.com/ros-controls/ros2_controllers)
under their [Apache 2.0 license](https://github.com/ros-controls/ros2_controllers/blob/master/LICENSE).
The installed license is a verbatim copy of that license. The plugin classes
and shared-memory integration are original code.
No upstream controller sources or shared libraries are bundled here.
