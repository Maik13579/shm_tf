# tf2_shm_ros

Use this package to ingest `/tf` and `/tf_static` from ROS 2 or to read the shared history through the C++ TF2 API. The listener is available as the `tf2_shm_listener` executable and the `tf2_shm_ros::Listener` component.

## Broadcast dynamic transforms

`tf2_shm_ros::TransformBroadcaster` accepts the same node, QoS, publisher options,
and `sendTransform()` calls as the stock dynamic broadcaster. Configure your
fixed edges in the listener first. The broadcaster finds and claims each
configured ring on its first send. [Listener configuration](../docs/getting-started.md#write-a-fixed-edge-directly)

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

The listener takes its domain ID from the ROS context. Clients must use that domain ID, plus the same shared-memory namespace and prefix. Frame names such as `robot/lidar` can be used in per-frame capacity overrides.

```yaml
tf2_shm_listener:
  ros__parameters:
    use_sim_time: false
    common:
      tf_topic: /tf
      tf_static_topic: /tf_static
      shm_namespace: robot_a
    registry:
      max_frames: 512
    buffer:
      default_capacity: 1024
      max_shm_bytes: 0
      preallocate_configured: false
      capacities:
        odom: 256
        robot/lidar: 512
    diagnostics:
      publish_rate: 1.0
```

`registry.max_frames` includes root frames. Dynamic capacities are powers of two. A 512-sample ring at a steady 100 Hz holds about 5.1 seconds between its oldest and newest samples. Static frames use a single sample. Capacity and namespace settings are read at startup. [Full parameter example](config/listener.yaml)

Keys under `buffer.capacities` are child frame names. Set `buffer.preallocate_configured: true` to reserve shared memory for those frames when the listener starts. They count toward `registry.max_frames` immediately. A frame's ring becomes available to clients when its first transform arrives. See `reserved_rings` in the listener diagnostics for the number of reservations still waiting for a transform.

`buffer.max_shm_bytes` caps the page-rounded discovery, registry, and ring
allocations for the current listener. The default `0` leaves the budget
unlimited. Startup fails if the discovery, registry, and any preallocated rings
exceed the budget. A new frame that would exceed it is rejected while existing
rings continue accepting samples. The listener logs the affected child frame
and reports the rejection count as `shm_budget_rejected` in diagnostics.

`ros2 tf2_shm recommend-capacities 10` generates per-frame capacity settings
for about ten seconds of history at the measured rate. [Capacity recommendations](../tf2_shm_cli/README.md#size-your-transform-history)

The listener uses TF2’s standard subscriber QoS, including retained `/tf_static` messages. With simulation time enabled, a backward clock jump clears dynamic histories and preserves static transforms. `buffer.sim_time_future_tolerance` controls how far a transform may lead the simulation clock. The default is one second. [Choosing ring sizes and settings](../docs/getting-started.md#choose-a-ring-size)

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
