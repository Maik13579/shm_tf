# Getting started

Use the same `ROS_DOMAIN_ID` in the listener and client terminals. The listener and clients need access to the same `/dev/shm` on a Linux host. The shared-memory objects are created with mode `0644`, subject to the listener’s umask. With a typical umask, other users who have access to that `/dev/shm` can read the stored transforms.

## Install from source

Place the checkout under `src/` in your ROS 2 workspace. Source your ROS 2 distribution, then run these commands from the workspace. The package manifests list the dependencies for the listener, native library, Python bindings, and benchmarks.

```bash
rosdep install --from-paths src -riy
colcon build --packages-up-to tf2_shm_ros tf2_shm_ros_py --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Read your first transform

Start the listener in one terminal.

```bash
ros2 run tf2_shm_ros tf2_shm_listener
```

In another terminal, publish a static transform from `map` to `lidar` with a translation of 1 m along X. If your robot already publishes TF, use its frame names instead.

```bash
ros2 run tf2_ros static_transform_publisher --x 1 --frame-id map --child-frame-id lidar
```

In a Python shell on the same host, read the transform. The translation is `[1.0, 0.0, 0.0]`.

```python
from tf2_shm import Buffer

with Buffer() as buffer:
    translation, rotation = buffer.lookup_pose("map", "lidar", timestamp_ns=0)
    print(translation)
```

Zero requests the latest transform. For a lookup at a sensor timestamp, pass that timestamp in integer nanoseconds. [C++ example](../tf2_shm_core/README.md#read-a-transform) · [Python examples](../tf2_shm_py/README.md)

## Set listener parameters

Save settings like these in `listener.yaml`. The shipped example includes the TF topics, shared-memory prefix, and diagnostic settings. [Full parameter example](../tf2_shm_ros/config/listener.yaml)

```yaml
tf2_shm_listener:
  ros__parameters:
    use_sim_time: false
    common:
      shm_namespace: robot_a
    registry:
      max_frames: 4096
    buffer:
      default_capacity: 512
      preallocate_configured: false
      capacities:
        odom: 256
        robot/lidar: 1024
```

```bash
ros2 run tf2_shm_ros tf2_shm_listener --ros-args --params-file listener.yaml
```

- Match the listener’s shared-memory namespace in the client. For this example, use `Buffer(shm_namespace="robot_a")`. The default namespace is `default`.
- Set `common.tf_topic` or `common.tf_static_topic` if your system remaps TF. Set `use_sim_time: true` when using a simulation or replay clock. By default, the listener rejects dynamic TF that leads the active simulation clock by more than one second. This keeps late packets from before a large rewind out of the new history. Set `buffer.sim_time_future_tolerance` in seconds if your publishers intentionally lead the clock, or set it to `-1.0` to disable the check.
- Size `registry.max_frames` for all frame names, including roots. The default is 4,096.
- Set `buffer.max_shm_bytes` to cap the listener’s shared-memory allocations. For example, `16777216` allows 16 MiB including the registry and any preallocated rings. The default is unlimited.
- Ring capacities, registry size, and shared-memory naming are set at listener startup. Restart the listener to apply changes. Dynamic histories then fill with new samples.

### Write a fixed edge directly

If a local producer uses the native writer API, reserve its edge under
`buffer.direct_writers`. The key is the **child** and the value is its fixed
parent.

```yaml
    buffer:
      direct_writers:
        odom: map
        base_link: odom
```

The listener creates these rings at startup using the same capacity settings.
One process at a time can claim each ring. A claimed ring accepts timestamped
poses directly, and waiting readers wake when a sample arrives. The listener
ignores `/tf` for the reserved children, including while their writer is offline.
Use ordinary TF for children that can change parent. Choose a timestamp source
consistent with the rest of the graph. Producers supply timestamps for direct
appends, including when using simulation time. Reopen the handle after a
listener restart. [C](standalone-c.md#write-one-configured-edge) ·
[C++](standalone-cpp.md#write-one-configured-edge) ·
[Python](standalone-python.md#write-one-configured-edge)

## Choose a ring size

A dynamic child frame normally gets one ring when its first transform arrives. Use `buffer.default_capacity` for most frames and add child frame names and their capacities under `buffer.capacities`. A static frame uses one sample.

With the listener running and TF publishing at its usual rate, generate capacities for ten seconds of history. This example uses the `robot_a` namespace from `listener.yaml` above.

```bash
ros2 tf2_shm --shm-namespace robot_a recommend-capacities 10 > ring-capacities.yaml
```

Each recommendation shows the measured publish rate, the minimum number of samples for the target duration, and the shared memory reserved by the rounded capacity. Restart the listener with the generated file after your regular settings. [Capacity recommendation details](../tf2_shm_cli/README.md#size-your-transform-history)

```bash
ros2 run tf2_shm_ros tf2_shm_listener --ros-args \
  --params-file listener.yaml --params-file ring-capacities.yaml
```

### Size a ring by hand

1. Multiply the frame’s publish rate in Hz by the number of seconds of history you need.
2. Round up to a whole sample and add one so the oldest and newest samples span the full interval.
3. Pick the next power of two at or above that count. Leave extra room for bursts.

For example, a 100 Hz frame that needs five seconds of history needs at least 501 samples. A 512-sample ring retains about 5.11 seconds at a steady 100 Hz and reserves 44 KiB on a host with 4 KiB pages.

Historical lookups need the requested time in every dynamic ring along the path. Check the per-frame retained history in `/diagnostics` and increase the capacity of any frame that drops samples too soon. [Listener parameters and diagnostics](../tf2_shm_ros/README.md)

Set `buffer.preallocate_configured: true` to reserve the configured dynamic rings at startup. This moves allocation out of the first TF callback. Budget shared memory and registry slots for every configured frame, including frames that never publish. A frame that publishes static TF first gets a one-sample ring and releases its reservation.

## Budget `/dev/shm`

The listener reserves the full capacity of every allocated ring, even if it contains only one sample. Readers map the same pages. A root frame takes a registry slot and has no ring.

| Object or workload                                      | Reserved with 4 KiB pages |
| ------------------------------------------------------- | ------------------------: |
| Discovery and default 4,096-frame registry              |                  1.26 MiB |
| One static transform                                    |                     4 KiB |
| One 256-sample dynamic ring                             |                    24 KiB |
| One 512-sample dynamic ring                             |                    44 KiB |
| One default 1,024-sample dynamic ring                   |                    84 KiB |
| 128 default dynamic rings, including discovery/registry |                 11.76 MiB |
| 100 dynamic + 100 static, including discovery/registry  |                  9.85 MiB |

Measure the host page size with `getconf PAGESIZE`. To size a custom configuration, round each object up to a page separately and add the results. The registry uses `64 + 320 × (max_frames + 1)` bytes. A ring of capacity `C` uses `align_up(64 + 16 × C, 64) + 64 × C` bytes before page rounding. The discovery object takes one page. Include configured rings when preallocation is enabled.

The listener reports page-rounded `reserved_shm_bytes` in `/diagnostics`. Its `allocated_bytes` field reports the sizes before page rounding. Use `df -h /dev/shm` to check total available space, including other applications and old objects that readers may still have mapped. If a replacement listener must start while readers are holding old mappings, allow room for both instances’ live pages. For example, reserve at least 24 MiB for two copies of the 128-ring workload, plus space for other shared-memory users.
