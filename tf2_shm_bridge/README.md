# tf2_shm_bridge

Write odometry, poses and transforms directly into the dynamic TF rings
reserved by the [listener](../docs/ros/listener-configuration.md). Use the
[C++ writer](#write-from-c) inside a producer or load a
[component](#bridge-a-ros-topic) for an existing ROS topic. Both paths use
the same conversion code. Neither publishes on `/tf`.

## Reserve the transforms

Each child frame has one writer. Start the listener with the desired child
to parent mappings under `buffer.direct_writers`. For example, save this
as `listener.yaml` for the examples below.

```yaml
tf2_shm_listener:
  ros__parameters:
    buffer:
      direct_writers:
        base_link: odom
        left_tool: base_link
        right_tool: base_link
```

```bash
ros2 run tf2_shm_ros tf2_shm_listener --ros-args --params-file listener.yaml
```

Use the same ROS domain, shared-memory prefix and namespace as the listener.
Choose one producer for each ring. For example, don't run the odometry
component if your controller already writes `odom → base_link`.
See [direct writers](../docs/direct-writers.md) for reservation and restart behavior.

## Write from C++

Add `<depend>tf2_shm_bridge</depend>` to your package manifest and link the
installed target in CMake.

```cmake
find_package(tf2_shm_bridge REQUIRED)
target_link_libraries(my_producer PRIVATE tf2_shm_bridge::writer)
```

Create one long-lived [Writer](include/tf2_shm_bridge/writer.hpp) and pass
messages by const reference. No subscription, executor or `rclcpp::init()`
is required. For odometry the default options use both frame names and the
timestamp from the message.

```cpp
#include <tf2_shm_bridge/writer.hpp>

tf2_shm_bridge::WriterOptions options;
options.shm_namespace = "default";
tf2_shm_bridge::Writer writer(options);

// Inside your producer, once per measurement
const auto result = writer.write(odometry);
if (!result) {
  // Inspect result.status or log result.description().
}
```

The same writer accepts all seven types in the table below. Set
`options.frame_id` and `options.child_frame_id` for frames the message lacks.
Nonempty options override message names. They **only change the names**.
The input pose must already be expressed in the configured parent frame.
The writer ignores twist and covariance.

Stamped inputs use their original `header.stamp`, including zero. For
headerless messages the C++ API **requires a timestamp in nanoseconds**
in the listener's clock domain. For example, use
`writer.write(pose, measurement_time.nanoseconds())`.

### C++ batches

Call `writer.writeBatch(messages)` for a vector of one stamped type. Each
element keeps its timestamp. For a vector of headerless messages pass one
explicit timestamp for the whole batch. Use separate calls for measurements
taken at different times.

```cpp
tf2_shm_bridge::WriterOptions tools;
tools.frame_id = "base_link";
tools.child_frame_ids = {"left_tool", "right_tool"};
tf2_shm_bridge::Writer tool_writer(tools);

std::vector<geometry_msgs::msg::Pose> poses{left_pose, right_pose};
const auto results = tool_writer.writeBatch(poses, measurement_time.nanoseconds());
```

- A configured `child_frame_ids` list overrides child names by index for
  batch calls only. Its size must match the vector length. A mismatch throws
  `std::invalid_argument` before the first write.
- With no list, each element follows the single-message frame rules. For
  example, a vector of stamped odometry can contain different child frames or
  successive samples for the same child.
- Writes occur in input order under one writer lock. Each insertion becomes
  visible independently. A failed insertion leaves other entries unaffected.
  The result vector has one entry per message.
- `WriteResult` converts to true for an accepted sample or an identical
  duplicate. `status` contains the core insert status when available.
  `description()` also explains missing reservations and attachment errors.
  A failed sample is never replayed. Later writes retry unavailable rings.
- The writer retains its claims until destruction or graph replacement. The
  first attachment and reconnection can open shared-memory objects. For a
  preclaimed handle in a real-time update loop, see
  [DirectRingWriter](../docs/api/cpp.md).

## Bridge a ROS topic

Each component subscribes to one relative topic named `input`. Remap it
to your source. The component name in the table has the namespace prefix
`tf2_shm_bridge::`. Batching is available only in the C++ API.

| ROS message | Component | Executable | Required parameters |
| --- | --- | --- | --- |
| `nav_msgs/msg/Odometry` | `OdometryBridge` | `odometry_bridge` | None |
| `geometry_msgs/msg/PoseStamped` | `PoseStampedBridge` | `pose_stamped_bridge` | `child_frame_id` |
| `geometry_msgs/msg/PoseWithCovarianceStamped` | `PoseWithCovarianceStampedBridge` | `pose_with_covariance_stamped_bridge` | `child_frame_id` |
| `geometry_msgs/msg/TransformStamped` | `TransformStampedBridge` | `transform_stamped_bridge` | None |
| `geometry_msgs/msg/Pose` | `PoseBridge` | `pose_bridge` | `frame_id`, `child_frame_id` |
| `geometry_msgs/msg/PoseWithCovariance` | `PoseWithCovarianceBridge` | `pose_with_covariance_bridge` | `frame_id`, `child_frame_id` |
| `geometry_msgs/msg/Transform` | `TransformBridge` | `transform_bridge` | `frame_id`, `child_frame_id` |

Start a standalone odometry bridge using the frame names in each message.

```bash
ros2 run tf2_shm_bridge odometry_bridge --ros-args -r input:=/wheel/odom
```

For a plain pose, supply both frame names. Headerless components stamp the
sample when the callback runs using the node's ROS clock. Set `use_sim_time`
when the source and listener operate on simulation time.

```bash
ros2 run tf2_shm_bridge pose_bridge --ros-args -r input:=/tool/pose \
  -p frame_id:=base_link -p child_frame_id:=left_tool
```

To load a component in an existing container, use its fully qualified plugin
name. Enable intra-process communication on both ends when the publisher
runs in the same container.

```bash
ros2 component load /ComponentManager tf2_shm_bridge tf2_shm_bridge::PoseStampedBridge \
  -r input:=/right/pose -p child_frame_id:=right_tool -e use_intra_process_comms:=true
```

The frame overrides, `common.shm_prefix` (default `tf2_shm`) and
`common.shm_namespace` (default `default`) are startup parameters.
The ROS context supplies the domain ID. For the standalone C++ writer,
`options.domain_id` defaults to the environment's `ROS_DOMAIN_ID` or zero.

Check a received transform with
`ros2 tf2_shm lookup odom base_link --timeout 5`.

### Change subscription QoS

All seven bridges use sensor-data QoS by default (`best_effort`, `keep_last`,
depth 5, `volatile`). You can override `reliability`, `history` and `depth` at
startup. Use the **fully resolved topic name** after remapping, including
any namespace. For example, to request reliable delivery and queue up to
10 messages on `/wheel/odom`, run

```bash
ros2 run tf2_shm_bridge odometry_bridge --ros-args -r input:=/wheel/odom \
  -p qos_overrides./wheel/odom.subscription.reliability:=reliable \
  -p qos_overrides./wheel/odom.subscription.depth:=10
```

For the same settings in a parameter file, save this as `bridge.yaml`.

```yaml
odometry_bridge:
  ros__parameters:
    qos_overrides:
      /wheel/odom:
        subscription:
          reliability: reliable
          history: keep_last
          depth: 10
```

```bash
ros2 run tf2_shm_bridge odometry_bridge --ros-args -r input:=/wheel/odom \
  --params-file bridge.yaml
```

Use `ros2 topic info /wheel/odom --verbose` to check the publisher and
subscription QoS. A `reliable` subscription requires a `reliable` publisher.
Keep `best_effort` if the publisher offers only best-effort delivery.
