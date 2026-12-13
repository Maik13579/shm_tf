# tf2_shm_preload

> [!WARNING]
> **Use this package for short-term testing and evaluation only.** The C++ shim
> libraries depend on the target ROS 2 build's TF2 ABI. For long-term use,
> integrate the `tf2_shm` buffer or broadcaster API into your application.

This package installs two independent C++ preload libraries and a Python
launcher. Select the adapter for each application process.

| Tool | Purpose |
| --- | --- |
| `libtf2_shm_preload.so` | Route C++ TF2 reads to shared memory. |
| `libtf2_shm_broadcaster_preload.so` | Route selected C++ dynamic broadcasts directly to shared memory. |
| `tf2_shm_python` | Route Python TF2 reads to shared memory. |

After sourcing the workspace, `ros2 pkg prefix tf2_shm_preload` gives the
install prefix for both libraries.

## C++ preload

The Linux library redirects stock C++ TF2 requests to one shared-memory
reader per process. All components in that process share its mappings and
lookup cache.

After sourcing the workspace, run this with the shared-memory listener running
and `map` and `base_link` available. The workspace adds the shim's directory to
`LD_LIBRARY_PATH`, and `ros2 run` finds the executable.

```bash
LD_PRELOAD=libtf2_shm_preload.so ros2 run tf2_ros tf2_echo map base_link
```

The shim sends standard TF subscriptions to `/_disabled/tf` and
`/_disabled/tf_static` when they are created. These topics appear in
`ros2 topic list --include-hidden-topics`. The original listeners remain in
place, and TF publishers keep their original topics. Run the shared-memory
listener in a separate process with `LD_PRELOAD` unset. Keep the hidden topics
free of publishers. Custom subscription names and applications that consume
raw TF messages need separate evaluation.

Set `TF2_SHM_NAMESPACE` and `TF2_SHM_PREFIX` on the client command if the listener
uses values other than `default` and `tf2_shm`. The reader uses the domain of
the initialized default ROS context, then `ROS_DOMAIN_ID`, then zero.

### Supported C++ APIs

| API                                                               | Preload behavior                                                            |
| ----------------------------------------------------------------- | --------------------------------------------------------------------------- |
| `lookupTransform()` and `canTransform()`                         | Shared memory for single-time and two-time calls, including timeouts.       |
| `waitForTransform()`, `cancel()`, and ROS message filters       | Shared-memory waits, using the stock timer interface for callback delivery. |
| Frame names, parent lookups, and YAML or text dumps                 | Read the shared history.                                                    |
| `setTransform()` and `clear()`                                  | Writes throw a TF2 exception. Clearing leaves shared history intact.        |

The async adapter starts one worker on the first deferred request. It can
watch up to 120 pending requests and requires the host kernel to support
and allow `futex_waitv()`, introduced in Linux 5.16. Each stock buffer keeps
its own ROS clock, timers, and callback lifetime. This path depends on the
clock-jump handler being released before the stock buffer's other TF state. Velocity queries and
direct `BufferCore` callback-registration calls are outside the evaluated API.
Use [`tf2_shm_ros::Buffer`](../tf2_shm_ros/README.md) for integrations that
need those APIs or control over lifetime.

The shim uses a single shared-memory graph per process. Redirected calls keep
using that graph when its listener is unavailable. Use a shim built against
the same TF2 build as the target application. The application must resolve
the supported calls through the dynamic linker.

### Try composed Nav2

Start the shared-memory listener with `use_sim_time:=true` for a simulation.
Then apply the preload library to the stock Nav2 launch. Use the same ROS
domain for both processes.

```bash
LD_PRELOAD=libtf2_shm_preload.so ros2 launch nav2_bringup tb3_simulation_launch.py \
  use_composition:=True use_rviz:=True headless:=True
```

Send a goal and check that it succeeds. Check `ros2 topic info /tf` and
`ros2 topic info /tf_static` to confirm that the shared-memory listener
receives live TF while the original listeners use the hidden topics.

In a composed Nav2 smoke test with a simulated planar robot, the goal
succeeded and eight subscriptions per TF topic moved off the live topics.
Clean teardown remains unverified in this setup. Nav2 lifecycle requests
timed out in both the stock TF2 and preload runs.

## C++ broadcaster preload

Load `libtf2_shm_broadcaster_preload.so` in the process that owns the dynamic
broadcaster. The shared-memory listener stays in its own process and reserves
the selected edges at startup. TF consumers can keep using their existing
buffers when `/tf` mirroring is enabled.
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

Both mirroring modes forward the original batch through the stock publisher,
with its QoS and remapping. `shm_only` removes selected samples from the ROS
message and forwards the remaining samples. Failed direct writes emit a
throttled message. In `shm_only`, failed selected samples are dropped. A
malformed configuration reports the error and passes sends through to TF2.

The shim exports only the two dynamic broadcaster send methods. The caller
filter names the immediate compiled caller, so it cannot distinguish two
nodes that send the same edge from the same library.

## Python launcher

`tf2_shm_python` replaces `tf2_ros.Buffer` with the Python shared-memory
buffer before loading an existing Python script or ROS entry point.
`TransformListener` skips subscriptions and the spin thread for that buffer.
It still associates the application's node with async callbacks and shutdown.

```bash
ros2 run --prefix tf2_shm_python my_package my_python_node
```

In a Python launch file, add the same prefix to the existing node action.

```python
from launch_ros.actions import Node

reader = Node(
    package="my_package",
    executable="my_python_node",
    prefix="tf2_shm_python",
)
```

For a Python module, use `tf2_shm_python -m my_package.my_module`. The launcher
passes the remaining arguments to the program. It uses the same
`TF2_SHM_NAMESPACE` and `TF2_SHM_PREFIX` environment variables as the C++
shim. The ROS domain comes from the buffer's node or the initialized default
context, with `ROS_DOMAIN_ID` as the fallback. For a separate ROS context
with a different domain, the application needs to construct `Buffer(node=node)`.

| API                                         | Python launcher behavior                                      |
| ------------------------------------------- | ------------------------------------------------------------- |
| Synchronous lookups and availability checks | Shared memory, including timeouts and two-time queries.        |
| Async waits and lookups                     | Shared memory through `asyncio` or `rclpy` futures.           |
| `TransformListener` and static listener   | Skip receiving TF for the replacement buffer.                  |
| Direct `tf2_py.BufferCore` use             | Uses the original TF2 implementation and listener.             |
| Local writes to the replacement buffer      | Raise a TF2 exception. The shared listener owns the history.  |

The application still runs its own ROS executor when it needs ROS callbacks.
TF topics, QoS, and history retention come from the shared-memory listener.
See the [ROS Python API table](../tf2_shm_ros_py/README.md#api-at-a-glance) for the buffer methods.
