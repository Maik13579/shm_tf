# Configure the ROS 2 listener

Use the same `ROS_DOMAIN_ID` in the listener and client terminals. The listener and clients need access to the same `/dev/shm` on a Linux host. The shared-memory objects are created with mode `0644`, subject to the listener’s umask. With a typical umask, other users who have access to that `/dev/shm` can read the stored transforms.

## Set listener parameters

Save settings like these in `listener.yaml`. The shipped example includes the TF topics, shared-memory prefix, and diagnostic settings. [Full parameter example](../../tf2_shm_ros/config/listener.yaml)

```yaml
tf2_shm_listener:
  ros__parameters:
    use_sim_time: false
    common:
      tf_topic: /tf
      tf_static_topic: /tf_static
      shm_namespace: robot_a
    registry:
      max_frames: 4096
    buffer:
      default_capacity: 512
      max_shm_bytes: 0
      preallocate_configured: false
      capacities:
        odom: 256
        robot/lidar: 1024
```

```bash
ros2 run tf2_shm_ros tf2_shm_listener --ros-args --params-file listener.yaml
```

- Match the listener’s shared-memory prefix and namespace in the client. For this example, use `Buffer(shm_namespace="robot_a")`. The default namespace is `default`.
- Set `common.tf_topic` or `common.tf_static_topic` if your system remaps TF. The listener uses standard TF2 subscriber QoS, including retained `/tf_static` messages. Set `use_sim_time: true` when using a simulation or replay clock. A backward clock jump clears dynamic histories and preserves static transforms. By default, the listener rejects dynamic TF that leads the active simulation clock by more than one second. This keeps late packets from before a large rewind out of the new history. Set `buffer.sim_time_future_tolerance` in seconds if your publishers intentionally lead the clock, or set it to `-1.0` to disable the check.
- Size `registry.max_frames` for all frame names, including roots. The default is 4,096.
- Set `buffer.max_shm_bytes` to cap the listener’s shared-memory allocations. For example, `16777216` allows 16 MiB including the registry and any preallocated rings. The default is unlimited.
- Ring capacities, registry size, and shared-memory naming are set at listener startup. Restart the listener to apply changes. Dynamic histories then fill with new samples.

### Load static transforms

Set `model.files` to a list of `.urdf`, `.yaml`, `.yml` and `.json` files in
load order. Later entries replace earlier transforms for the same child.
For example, list a YAML calibration patch after the robot URDF.
Set `model.frame_prefix` to prefix both frame names. An optional
`robot_description` parameter supplies expanded URDF XML after the files.
See the [loader guide](../model-loaders.md) for examples and conflict handling.

### Reserve child prefixes for queued transforms

Use [transform writers](../transform-writers.md) for static mounts, new child IDs and changing parents.
Each `buffer.transform_writers.<name>` contains required `child_prefixes` and optional
`queue_capacity`, `ring_capacity` and `max_children`. The startup budget includes
one shared control page and a page-rounded `128 + 592 × queue_capacity` bytes
per queue. A single default queue costs 80 KiB on a 4 KiB page system before
allocating any child histories.

For the [camera example](../transform-writers.md#send-a-mount-and-a-detection),
save the following as `camera.yaml`. Run
`ros2 run tf2_shm_ros tf2_shm_listener --ros-args --params-file camera.yaml`.

```yaml
tf2_shm_listener:
  ros__parameters:
    buffer:
      transform_writers:
        camera:
          child_prefixes: ["tag_", "camera/"]
          queue_capacity: 128
          ring_capacity: 32
          max_children: 512
```

The listener ignores these children on both TF topics. The native producer
uses the same queue API whether the owner is a server or a listener.
Use the same clock as the rest of the graph. The listener's future-stamp
check applies only to topic input.

### Write a fixed edge directly

If a local producer uses a direct writer, reserve its edge under
`buffer.direct_writers`. The key is the **child** and the value is its fixed
parent. This example reserves the `map → odom` and `odom → base_link` edges.

```yaml
    buffer:
      direct_writers:
        odom: map
        base_link: odom
```

The listener creates these rings at startup using the same capacity settings.
It ignores `/tf` for the reserved children, including while their direct
writer is offline. [When to use direct writers and how to connect a producer](../direct-writers.md)

## Choose a ring size

A dynamic child frame normally gets one ring when its first transform arrives. Use `buffer.default_capacity` for most frames and add child frame names and their capacities under `buffer.capacities`. Static frames use one-sample rings packed into shared pages.

With the listener running and TF publishing at its usual rate, generate capacities for ten seconds of history. This example uses the `robot_a` namespace from `listener.yaml` above.

```bash
ros2 tf2_shm --shm-namespace robot_a recommend-capacities 10 > ring-capacities.yaml
```

Each recommendation shows the measured publish rate, the minimum number of samples for the target duration, and the shared memory reserved by the rounded capacity. Restart the listener with the generated file after your regular settings. [Capacity recommendation details](../../tf2_shm_cli/README.md#size-your-transform-history)

```bash
ros2 run tf2_shm_ros tf2_shm_listener --ros-args \
  --params-file listener.yaml --params-file ring-capacities.yaml
```

### Size a ring by hand

1. Multiply the frame’s publish rate in Hz by the number of seconds of history you need.
2. Round up to a whole sample and add one so the oldest and newest samples span the full interval.
3. Pick the next power of two at or above that count. Leave extra room for bursts.

For example, a 100 Hz frame that needs five seconds of history needs at least 501 samples. A 512-sample ring retains about 5.11 seconds at a steady 100 Hz and reserves 44 KiB on a host with 4 KiB pages.

Historical lookups need the requested time in every dynamic ring along the path. Check the per-frame retained history in `/diagnostics` and increase the capacity of any frame that drops samples too soon. [Listener diagnostics](../../tf2_shm_ros/README.md#diagnostics)

Set `buffer.preallocate_configured: true` to reserve the configured dynamic rings at startup. This moves allocation out of the first TF callback. Budget shared memory and registry slots for every configured frame, including frames that never publish. Reserved rings become readable after the first sample. The listener diagnostic `reserved_rings` counts reservations still waiting. A frame that publishes static TF first gets a one-sample ring and releases its reservation.

## Budget `/dev/shm`

`buffer.max_shm_bytes` caps the page-rounded discovery, registry, direct-writer control, input queue and ring
allocations for the current listener. The default `0` leaves the budget
unlimited. Startup fails if the discovery, registry, and any preallocated rings
exceed the budget. A new frame that would exceed it is rejected while existing
rings continue accepting samples. The listener logs the affected child frame
and reports the rejection count as `shm_budget_rejected` in diagnostics.

The listener reserves the full capacity of every allocated ring, even if it contains only one sample. Readers map the same pages. A root frame takes a registry slot and has no ring.

| Object or workload                                      | Reserved with 4 KiB pages |
| ------------------------------------------------------- | ------------------------: |
| Discovery and default 4,096-frame registry              |                  1.26 MiB |
| One static transform                                    |                     4 KiB |
| 100 static transforms                                   |                    20 KiB |
| One 256-sample dynamic ring                             |                    24 KiB |
| One 512-sample dynamic ring                             |                    44 KiB |
| One default 1,024-sample dynamic ring                   |                    84 KiB |
| 128 default dynamic rings, including discovery/registry |                 11.76 MiB |
| 100 dynamic + 100 static, including discovery/registry  |                  9.48 MiB |

Measure the host page size with `getconf PAGESIZE`. To size a custom configuration, round each object up to a page separately and add the results. The registry uses `64 + 320 × (max_frames + 1)` bytes. A ring of capacity `C` uses `align_up(64 + 16 × C, 64) + 64 × C` bytes before page rounding. Each 192-byte static ring occupies a slot in a shared page, with 21 slots per 4 KiB page. Count one page for each group of up to 21 static rings on those hosts. The discovery object takes one page. Include configured rings when preallocation is enabled.

When you configure one or more direct writers, also budget for **one control
object per listener**. Its size is `64 + 12 × number_of_direct_rings` bytes on
the supported platforms, rounded up to a page. On a 4 KiB system, 1–336 direct
rings add 4 KiB in total for control data. Count both local and relay-imported
rings. Their dynamic rings are allocated at startup even when
`preallocate_configured` is false. For example, two direct rings of capacity
1,024 add `2 × 84 KiB + 4 KiB = 172 KiB` to the discovery and registry budget.

The listener reports page-rounded `reserved_shm_bytes` in `/diagnostics`. Its `allocated_bytes` field reports the sizes before page rounding. Use `df -h /dev/shm` to check total available space, including other applications and old objects that readers may still have mapped. If a replacement listener must start while readers are holding old mappings, allow room for both instances’ live pages. For example, reserve at least 24 MiB for two copies of the 128-ring workload, plus space for other shared-memory users.
