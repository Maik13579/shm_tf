# Run a two-PC robot

The control PC knows how far a rover has driven and how its mast is turning.
The navigation PC estimates the rover's position in a map. Both PCs need to
look up the mast pose in `map`. Each runs a local listener and a relay.

| Transform | Owner | Producer in the demo | On a robot |
| --- | --- | --- | --- |
| `odom → base_link` | Control | Synthetic odometry via a direct broadcaster | [Base controller](../../adapted/tf2_shm_controllers/README.md) |
| `base_link → mast` | Control | [Robot state publisher](../../adapted/tf2_shm_robot_state_publisher/README.md) reading synthetic joint states | Same publisher reading encoder data |
| `map → odom` | Navigation | [Global EKF](../../adapted/tf2_shm_robot_localization/README.md) reading synthetic global poses and relayed odometry TF | Same EKF using a real global pose source |

```mermaid
flowchart LR
  subgraph Control
    Base["Base odometry"] --> A["Local history"]
    J["Joint states"] --> R["Robot state publisher"] --> A
    A <--> RA["Relay"]
  end
  subgraph Navigation
    RB["Relay"] <--> B["Local history"]
    G["Global pose"] --> E["EKF"]
    B -->|odom to base_link| E
    E -->|map to odom| B
    B --> Q["Local TF queries"]
  end
  RA <-->|TCP| RB
```

## Run the demo

Use the [full ROS build](../ros/install.md#full-ros-installation) and source it
in every terminal. Run these commands from `docs/examples`. The demo starts
the real publisher and EKF with [synthetic inputs](demo_inputs.py). It sends
no motion commands and requires no hardware, map server or Nav2 installation.

1. Edit [robot.yaml](robot.yaml) with the two PCs' IPv4 addresses. Copy the
   same example directory to both PCs. Synchronize their clocks and allow TCP
   port 18500 between them.
2. To try both roles on **one machine**, use `127.0.0.1` for control and
   `127.0.0.2` for navigation in the YAML. Keep the two ROS domain IDs below
   distinct so the listeners have separate shared-memory graphs.

On the control PC, start the listener, relay, robot state publisher and inputs.

```bash
export ROS_DOMAIN_ID=178
ros2 launch ./rover.launch.py host:=control demo:=true
```

On the navigation PC, start the listener, relay, global EKF and inputs.

```bash
export ROS_DOMAIN_ID=179
ros2 launch ./rover.launch.py host:=navigation demo:=true
```

If your version of robot_localization uses lifecycle nodes, configure and
activate the EKF in a second navigation terminal with `ROS_DOMAIN_ID=179`.

```bash
ros2 lifecycle set /ekf_filter_node configure
ros2 lifecycle set /ekf_filter_node activate
```

Check the result in another terminal on either PC. Use the domain of the
local role. All readers use the `rover` shared-memory namespace.

```bash
export ROS_DOMAIN_ID=179  # Use 178 on control.
ros2 tf2_shm --shm-namespace rover lookup map mast --timeout 5
ros2 tf2_shm --shm-namespace rover watch map mast --rate 2
```

Expect a translation close to **(3.5, 0, 1) metres** and changing yaw. The
base is 1 m along X in odometry and 3 m along X in the map. The EKF therefore
estimates a 2 m offset between `map` and `odom`. The [URDF](rover.urdf)
places the mast another 0.5 m forward and 1 m up. The two ROS domains keep
DDS traffic separate, so the complete chain requires the TCP relay.

Stop the watch and both launches with Ctrl+C. For connection issues or
missing samples, see [reservations and outages](../distributed.md#check-the-reservations).

## Replace the demo inputs

[rover.launch.py](rover.launch.py) defaults to `demo:=false`. Start the same
two commands without `demo:=true` after adapting these files to your robot.

- **Control** — Merge [controller.yaml](controller.yaml) into your existing
  differential-drive controller configuration. Start your hardware and
  controller manager as usual. Preserve the wheel dimensions and joint names.
  The adapted controller writes directly even with `enable_odom_tf: false`.
  Replace the example URDF and supply `/joint_states`. List every movable
  child in `robot.yaml` with its parent and `direct: true`. Supply fixed
  transforms locally on each PC that needs them.
- **Navigation** — Adapt [ekf.yaml](ekf.yaml) to your measurements. The
  example expects `geometry_msgs/msg/PoseWithCovarianceStamped` on
  `/global_pose` in `map`. Keep `world_frame: map` so the EKF owns
  `map → odom`. Run only one localization source for that edge.
- **Nav2** — Start your existing navigation stack separately. Stock TF2
  consumers need ROS TF. To use the standard broadcasters across PCs, share
  a ROS domain and enable the controller's `enable_odom_tf`, the publisher's
  `ros.publish_dynamic` in the launch file and the EKF's
  `ros.publish_dynamic` in its YAML. Keep `publish_tf: true` on the EKF.
  Disable competing `map → odom` output from AMCL. The relay forwards TF
  samples only. Arrange delivery of scans, maps, odometry messages and
  commands separately.
