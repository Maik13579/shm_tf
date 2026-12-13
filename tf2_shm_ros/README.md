# tf2_shm_ros

[Getting started with ROS 2 C++](../docs/ros-cpp.md) · [Listener configuration](../docs/listener-configuration.md)

Use this package to ingest `/tf` and `/tf_static` from ROS 2 or to read the shared history through the C++ TF2 API. The listener is available as the `tf2_shm_listener` executable and the `tf2_shm_ros::Listener` component.

## Broadcast dynamic transforms

`tf2_shm_ros::TransformBroadcaster` accepts the same node, QoS, publisher options,
and `sendTransform()` calls as the stock dynamic broadcaster. Configure your
fixed edges in the listener first. The broadcaster finds and claims each
configured ring on its first send. [Listener configuration](../docs/listener-configuration.md#write-a-fixed-edge-directly)

```cpp
#include <tf2_shm_ros/transform_broadcaster.hpp>

tf2_shm_ros::BroadcasterOptions options;
options.shm_namespace = "robot_a";
options.mode = tf2_shm_ros::BroadcastMode::shm_then_tf;
tf2_shm_ros::TransformBroadcaster broadcaster(node, options);
broadcaster.sendTransform(transform);
```

| Mode | Behavior |
| --- | --- |
| `shm_only` | Append directly. Creates no ROS publisher and reports an error if an edge cannot be written. |
| `shm_then_tf` (default) | Append to configured rings first, then publish the original ROS message. |
| `tf_then_shm` | Publish the ROS message first, then append to configured rings. |

Both mirroring modes publish the original batch through `/tf` with the
requested QoS and ROS remapping, including transforms for ordinary children.
Claims are reopened when the listener is replaced. Use the same namespace
and prefix as the listener. The ROS domain comes from the node unless
`options.domain_id` is set.

## C++ ROS message wrapper

`tf2_shm_ros::Buffer` implements ROS 2 TF2 lookup and async interfaces. A successful lookup returns a `geometry_msgs::msg::TransformStamped`. A failed lookup throws the corresponding TF2 exception. The buffer takes its domain from explicit options, then the node context if provided, then `ROS_DOMAIN_ID`. The final default is zero.

```cpp
#include <tf2_shm_ros/buffer.hpp>

tf2_shm_ros::BufferOptions options;
options.domain_id = 7;
options.shm_namespace = "robot_a";
tf2_shm_ros::Buffer buffer(options);

const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);  // Zero requests the latest transform.
const auto timeout = rclcpp::Duration::from_seconds(0.1);
const auto tf = buffer.lookupTransform("map", "robot/lidar", stamp, timeout);
```

Use `buffer.native()` for frame handles, matrices, or batches. Integrations that require a concrete `tf2_ros::Buffer` need an adapter.

Set `options.use_shared_backend = false` to give this buffer its own local
cache. With the default settings, `clear()` evicts the cache for all buffers in
the process that share the same backend.

## API at a glance

| API                                                        | Result or purpose                                                                                    |
| ---------------------------------------------------------- | ---------------------------------------------------------------------------------------------------- |
| `lookupTransform`, `canTransform`                          | Get a `TransformStamped` or check availability. Both support two-time queries through a fixed frame. |
| `waitForTransform`, `cancel`                               | Get a TF2 future or cancel a pending request.                                                        |
| `transform`                                                | Apply TF2’s registered conversion for a stamped message, at one time or through a fixed frame.       |
| `lookupVelocity`                                           | Get linear and angular velocity as a `VelocityStamped`.                                              |
| `getAllFrameNames`, `allFramesAsYAML`, `allFramesAsString` | Inspect the frame graph.                                                                             |
| `native()`                                                 | Get the native reader for handles, matrices, batches, and path preparation.                          |
| `clear()`, `setTransform()`                                | Refresh local caches or explicitly reject a write. The listener owns the shared history.             |

Lookup, availability, async waiting, and velocity accept both `tf2::TimePoint` with `tf2::Duration` and `rclcpp::Time` with `rclcpp::Duration`. Use a timestamp from the same clock as the TF publishers. Wait timeouts measure elapsed time even if ROS simulation time stops.

## Listener configuration

The listener and its clients use the same domain ID, shared-memory prefix,
and namespace. See the [listener configuration guide](../docs/listener-configuration.md)
for topics, simulation time, capacities, and memory limits.

## Use a MessageFilter

Specify `tf2_shm_ros::Buffer` as the filter’s buffer type. A buffer constructed from a node delivers deferred callbacks on that node’s executor. The executor can keep processing other callbacks while the reader waits for a transform.

```cpp
#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2_ros/message_filter.hpp>
#include <tf2_shm_ros/buffer.hpp>

tf2_shm_ros::Buffer buffer(*node);
tf2_ros::MessageFilter<geometry_msgs::msg::PointStamped, tf2_shm_ros::Buffer>
  filter(buffer, "map", 16, node);
```

When `MessageFilter` takes grouped node interfaces, pass `*node` as the fourth argument to `filter`.

`waitForTransform()` returns a TF2 future. `cancel()` cancels a pending request and suppresses its callback. A ready transform completes inline. Deferred requests start one worker per shared backend on first use, with up to 128 pending requests per buffer. The worker waits on the relevant shared-memory notifications and hands callbacks to the ROS executor. Direct callbacks without an executor, requests beyond the futex vector limit, and systems without `futex_waitv()` use individual waits. Shutting down the attached ROS context wakes both blocking and deferred lookups.

The listener owns transform history. `setTransform()` returns false, `clear()` refreshes local caches, and the compatibility constructor’s cache duration does not change listener retention. That constructor can expose the optional `tf2_frames` service when given a node.

## Diagnostics

The listener publishes `diagnostic_msgs/msg/DiagnosticArray` on `/diagnostics`. Use the per-frame values to check a frame’s parent, retained sample count, oldest and latest timestamps, and estimated publish rate. The listener summary reports rejected samples, clock resets, wake calls, and page-rounded shared-memory use in `reserved_shm_bytes`. An out-of-order warning names the child and includes both timestamps. [Architecture and lifecycle](../docs/architecture.md)
