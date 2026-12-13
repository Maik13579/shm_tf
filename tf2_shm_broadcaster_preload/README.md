# tf2_shm_broadcaster_preload

This experimental Linux shim evaluates direct writes from existing C++
`tf2_ros::TransformBroadcaster` applications. Load it in the process that owns
the dynamic broadcaster. The shared-memory listener stays in its own process
and reserves the selected edges at startup.
[Configure fixed edges](../docs/listener-configuration.md#write-a-fixed-edge-directly)

For example, after reserving `odom: map` in the listener, start AMCL with
the shim and the appropriate localization parameters.

```bash
ros2 run --prefix 'env LD_PRELOAD=libtf2_shm_broadcaster_preload.so TF2_SHM_BROADCAST_EDGES=map:odom TF2_SHM_BROADCAST_CALLER=libamcl_core.so' nav2_amcl amcl
```

| Environment variable | Purpose |
| --- | --- |
| `TF2_SHM_BROADCAST_EDGES` | Comma-separated exact `parent:child` pairs. An empty list passes all sends through to TF2. |
| `TF2_SHM_BROADCAST_MODE` | `shm_then_tf` by default, `tf_then_shm`, or `shm_only`. |
| `TF2_SHM_BROADCAST_CALLER` | Optional exact basename of the calling shared library or executable. Use this to narrow selection in a component container. |
| `TF2_SHM_NAMESPACE`, `TF2_SHM_PREFIX` | Match the listener, with defaults of `default` and `tf2_shm`. |
| `TF2_SHM_BROADCAST_DOMAIN_ID` | Override the shared-memory domain when the producer uses a different domain from `ROS_DOMAIN_ID`. |

Both mirrors forward the original batch through the stock publisher, with its
QoS and remapping. `shm_only` removes selected samples from the ROS message
and forwards the remaining samples. Failed direct writes emit a throttled
message. In `shm_only`, failed selected samples are dropped. A malformed
configuration reports the error and passes sends through to TF2.

The shim exports only the two dynamic broadcaster send methods. The caller
filter names the immediate compiled caller, so it cannot distinguish two
nodes that send the same edge from the same library.
