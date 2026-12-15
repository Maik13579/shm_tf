# tf2_shm_robot_localization

Run the [robot_localization](https://github.com/cra-ros-pkg/robot_localization)
EKF or UKF with shared-memory TF reads and writes. Keep your filter YAML, node
names, sensor topics, services and `odometry/filtered` subscribers. Change the
package in your launch file to `tf2_shm_robot_localization` and keep the
executable name `ekf_node` or `ukf_node`. No preload shim is required.

## Choose a writer for each transform

| Filter setting | Reads from shared memory | Writes directly |
| --- | --- | --- |
| `world_frame: odom` | Sensor transforms | `odom → base_link` |
| `world_frame: map` | Sensor transforms and `odom → base_link` | `map → odom` |

These are the default frame names. Use the actual output frames when configuring
the listener, including any prefix or `base_link_frame_output` override.

Each ring has **one writer**. If the local filter publishes `odom → base_link`,
disable that TF in the controller. The controller can still publish wheel
odometry for the filter. If the controller owns the edge, a global filter can
read it and write `map → odom` independently.

## Run a filter

Start the [listener](../../docs/ros/listener-configuration.md) with a reservation for
each direct writer. For a local and a global filter, save this as `listener.yaml`.
The keys are child frames. Remove the second entry for a local filter alone.

```yaml
tf2_shm_listener:
  ros__parameters:
    buffer:
      direct_writers:
        base_link: odom
        odom: map
```

```bash
ros2 run tf2_shm_ros tf2_shm_listener --ros-args --params-file listener.yaml
```

In another terminal, run one of these commands with your existing filter YAML.

```bash
ros2 run tf2_shm_robot_localization ekf_node --ros-args --params-file ekf.yaml
ros2 run tf2_shm_robot_localization ukf_node --ros-args --params-file ukf.yaml
```

When the installed upstream filters use lifecycle nodes, configure and activate
the node through your lifecycle manager or the CLI. For the default EKF name, run

```bash
ros2 lifecycle set /ekf_filter_node configure
ros2 lifecycle set /ekf_filter_node activate
```

## Load as components

Both executables use the same component factories as a ROS 2 container.
For example, use the following action in a Python launch file. Supply the
paths to your local and global filter parameter files as `ekf_yaml` and
`ukf_yaml`.

```python
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

filters = ComposableNodeContainer(
    name="localization",
    namespace="",
    package="rclcpp_components",
    executable="component_container",
    composable_node_descriptions=[
        ComposableNode(
            package="tf2_shm_robot_localization",
            plugin="tf2_shm_robot_localization::Ekf",
            name="ekf_filter_node",
            namespace="local",
            parameters=[ekf_yaml],
            extra_arguments=[{"use_intra_process_comms": True}],
        ),
        ComposableNode(
            package="tf2_shm_robot_localization",
            plugin="tf2_shm_robot_localization::Ukf",
            name="ukf_filter_node",
            namespace="global",
            parameters=[ukf_yaml],
            extra_arguments=[{"use_intra_process_comms": True}],
        ),
    ],
)
```

Use parameter files that match the namespaced nodes. For this two-filter
example, set `world_frame` to `odom` locally and `map` globally. If your
upstream version uses lifecycle nodes, configure and activate
`/local/ekf_filter_node` and `/global/ukf_filter_node` after loading.

Enable `use_intra_process_comms` on sensor publishers and odometry consumers
in the same container to use the intra-process message path. The listener and
other TF readers can run in separate processes. The direct shared-memory
writes work in both deployment modes.

## TF settings

| Parameter | Default | Effect |
| --- | --- | --- |
| `publish_tf` | `true` | Upstream switch for both the direct write and ROS TF publication. |
| `ros.publish_dynamic` | `true` | Send the same stamped transform through the standard ROS broadcaster after the direct write attempt. Set to `false` for shared-memory output only. |
| `common.shm_namespace` | `default` | Match the listener's shared-memory namespace. |
| `common.shm_prefix` | `tf2_shm` | Match the listener's shared-memory prefix. |

Use the same ROS domain and shared-memory mount as the listener. The filter
reads TF from the shared graph, including the upstream fallback to the latest
transform. Make sure required sensor transforms reach that graph. A filter
reset clears its own lookup cache and leaves the shared history intact.

A missing reservation, wrong parent or busy ring produces a throttled warning.
The filter keeps publishing odometry and any enabled ROS TF. It retries the
writer on later updates and can reconnect after a listener restart. The
listener ignores ROS TF for [reserved children](../../docs/direct-writers.md),
so a ROS copy cannot fill a reserved ring whose direct writer is unavailable.

Dynamic rings require increasing timestamps. If you enable
`permit_corrected_publication`, ROS can receive a corrected transform at an
old timestamp. The ring keeps its existing sample and rejects that correction.

## Upstream code and changes

The adapter links the installed `robot_localization` library. Upstream handles
sensor callbacks, fusion, parameters and services. During initialization or
lifecycle configuration, the adapter releases the private TF listener created
by the upstream constructor and installs a buffer that delegates timed lookups
to `tf2_shm_ros::Buffer`.

Upstream binds its timer to a non-virtual
[`RosFilter::periodicUpdate`](https://github.com/cra-ros-pkg/robot_localization/blob/4.0.0/src/ros_filter.cpp#L2409-L2603).
The adapter replaces that timer at the same frequency and adapts this method
in [periodic_update.cpp](src/periodic_update.cpp). Both output paths write
the final transform, including `transform_time_offset`, using a cached
`DirectRingWriter` before optional ROS publication. The build checks the
installed headers for lifecycle, differentiation and odometry lookup APIs.
The tests compare both filters against the installed upstream implementation.

New adapter code is under [Apache-2.0](LICENSE). The adapted update method and
[component startup code](src/components.cpp) retain their BSD-3-Clause notices. See the upstream
[license](LICENSE.robot_localization) and [source notices](NOTICE.robot_localization).
