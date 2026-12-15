# Adapted ROS 2 packages

These packages adapt upstream ROS 2 software to write transforms directly to
shared memory. Local readers can use each transform as soon as the producer
writes it, without waiting for a ROS TF message to reach the listener.
Each package works independently and requires no preload shim.

| Package | Upstream project | What changes |
| --- | --- | --- |
| [tf2_shm_controllers](tf2_shm_controllers/README.md) | [ros2_controllers](https://github.com/ros-controls/ros2_controllers) | Derived controller plugins write the mobile base transform during each odometry update. |
| [tf2_shm_gz_bridge](tf2_shm_gz_bridge/README.md) | [ros_gz_bridge](https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_bridge) | A Gazebo Transport callback converts pose arrays, writes dynamic TF rings and optionally publishes the ROS batch. |
| [tf2_shm_robot_localization](tf2_shm_robot_localization/README.md) | [robot_localization](https://github.com/cra-ros-pkg/robot_localization) | EKF and UKF components read sensor and odometry transforms from shared memory and write the filtered transform directly. |
| [tf2_shm_robot_state_publisher](tf2_shm_robot_state_publisher/README.md) | [robot_state_publisher](https://github.com/ros/robot_state_publisher) | The publisher writes movable joint transforms directly. A URDF tool generates the listener reservations. |

## Choose one writer per child frame

The [listener](../docs/ros/listener-configuration.md) owns the graph and reserves
the [direct writer rings](../docs/direct-writers.md). List each child frame
with its parent in the listener configuration. For example, a robot with
local odometry, global localization and an arm might use

```yaml
tf2_shm_listener:
  ros__parameters:
    buffer:
      direct_writers:
        base_link: odom    # Local filter or base controller
        odom: map          # Global filter
        arm: base_link     # Robot state publisher
```

If a local filter owns `odom → base_link`, use the upstream controller with
its odometry TF disabled and feed its odometry topic to the filter. Setting
`enable_odom_tf: false` on an adapted controller only disables its ROS TF
publication. It still tries to claim the ring.

If the adapted controller owns `odom → base_link`, a global filter can read
that edge and write `map → odom`. The robot state publisher can supply
movable joints in either setup. Leave fixed joints on `/tf_static`.

In simulation, the Gazebo bridge can own the base transform when Gazebo
provides odometry. Disable competing writers for that child frame.

The package READMEs describe setup, ROS publication options, upstream code
and license notices. The directory layout keeps the original ROS package
names and works with normal colcon package discovery.
