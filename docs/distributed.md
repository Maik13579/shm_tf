# One robot, multiple PCs

Use a [relay](../tf2_shm_relay/README.md) when different PCs on the same
robot produce transforms that other PCs need locally. Each PC runs its own
listener and keeps its own history. Applications continue to query their
local buffer, even when the network is down.

Use **fixed edges** for odometry and other known transforms. For detectors
that discover new children or change parents, reserve a **child prefix** on
the producing host. Both modes use the same TCP connection.
Make static transforms available separately on each PC.

For a runnable example with synthetic wheel odometry, a moving joint and
a global EKF, see [Run a two-PC robot](examples/README.md).

## Configure the robot once

Start with [robot.yaml](../tf2_shm_ros/config/robot.yaml). Change the IP
addresses to match the robot, then copy the same file to every PC. Each
address must be a distinct local IPv4 address on the corresponding PC.

In this example, the base controller writes odometry directly on `control`.
Localization publishes `map → odom` on the ROS TF topic on `navigation`.
The camera software on `perception` needs the complete `map → odom → base_link`
chain, but publishes neither edge.

```yaml
listener:
  common:
    shm_prefix: tf2_shm
    shm_namespace: default
  buffer:
    default_capacity: 1024
    capacities:
      base_link: 2048
      odom: 256
  diagnostics:
    enabled: true
    publish_rate: 1.0

relay:
  port: 18500
  hosts:
    control:
      address: 192.168.1.10
      frames:
        base_link:
          parent: odom
          direct: true
        imu_link:
          parent: base_link
          direct: true
          export: false
    navigation:
      address: 192.168.1.11
      frames:
        odom:
          parent: map
    perception:
      address: 192.168.1.12
```

Put [listener settings](ros/listener-configuration.md) directly under `listener`,
without a node name or `ros__parameters` wrapper. Under each host, key
`frames` by child name. Omit `frames` for a PC that only receives data.

| Setting | Default | Meaning |
| --- | --- | --- |
| `parent` | Required | Fixed parent of this child. |
| `direct` | `false` | A local [direct writer](direct-writers.md) supplies the ring when true. Otherwise the listener accepts ROS TF. |
| `export` | `true` | Send this edge to the other PCs through the relay. |

The shorthand `odom: map` means `parent: map` with both defaults. Set
`direct: true` only if the producer actually writes to shared memory.
The listener ignores TF messages for a reserved child even if its direct
writer is offline.

## Relay dynamically discovered children

Suppose a detector on `perception` publishes `front_camera → tag_42`, then
sees the same tag on `rear_camera`. Add a [transform writer](transform-writers.md)
to the existing `perception` entry. The following excerpt shows only the
settings to merge into the three-host file above.

```yaml
relay:
  import_queue_capacity: 512
  hosts:
    perception:
      address: 192.168.1.12
      transform_writers:
        camera:
          child_prefixes: ["tag_"]
          queue_capacity: 128
          ring_capacity: 32
          max_children: 512
```

With `host:=perception`, the launch file creates the local `camera` queue.
Static entries remain local. Load shared mounts on each PC using
[model files](model-loaders.md) outside the reserved detector prefixes.

The detector must write through `TransformWriter("camera")`. Other hosts get
one queue named `relay` for all incoming prefixes. Their local history
settings determine how many samples they retain. Neither the detector nor
the relay needs to know tag IDs in advance. Both parents must be connected
to the remote TF tree for lookups through those frames to succeed.

Each prefix belongs to one host and cannot overlap another prefix or any
configured fixed child. The name `relay` is reserved. The launch file
rejects duplicate queue names between listener and generated settings.
A queue configured only in the listener stays local. The listener ignores
matching TF messages while a prefix is reserved, even when its peer is down.

The default import queue holds 128 pending samples shared by all peers.
Size it for bursts, including one sample per known child on reconnect.
A full queue drops new arrivals. Check listener diagnostics for refusals
and graph rejections. For configuration and limits see the
[native relay guide](../tf2_shm_relay/README.md#dynamic-exports).

## Start the robot

[Build and source the workspace](ros/install.md) on each PC. Run **one** of
these commands on each host from the directory containing `robot.yaml`.

```bash
# Control PC
ros2 launch tf2_shm_ros distributed.launch.py config:=robot.yaml host:=control

# Navigation PC
ros2 launch tf2_shm_ros distributed.launch.py config:=robot.yaml host:=navigation

# Perception PC
ros2 launch tf2_shm_ros distributed.launch.py config:=robot.yaml host:=perception
```

The launch file starts both the listener and the native relay. Add
`use_composition:=true` to run the listener in a component container. The
relay remains a separate process. Omitting `host` starts the listener with
just the shared listener settings, without the relay or any host reservations.

Each host can override `shm_namespace` and `shm_prefix` alongside `address`.
The listener and relay use the same resolved values. Match these settings
in local readers and writers. If you specify `domain_id` for a host, it must
match that host's `ROS_DOMAIN_ID`. TCP links can span ROS domains.

## Check the reservations

Before starting any processes, preview the selected host's settings.

```bash
tf2_shm_relay --config robot.yaml --host navigation --print-reservations
```

The launch file reserves every locally direct child and every exported
child owned by another host. It rejects a manual `buffer.direct_writers`
entry in this file. The regular single-PC launch files still accept it.

| Host | Reserved for local producers | Reserved for incoming TCP samples |
| --- | --- | --- |
| `control` | `base_link`, `imu_link` | `odom` |
| `navigation` | None | `base_link` |
| `perception` | None | `base_link`, `odom` |

After the producers start, check the graph on the perception PC.

```bash
ros2 tf2_shm info base_link
ros2 tf2_shm info odom
ros2 tf2_shm doctor map base_link
```

If a ring is empty, check its owner and the relay connection. A reserved
ring can exist before its first sample arrives.

**The relay does not change DDS routing.** Setting `export: false` excludes
`imu_link` from TCP. If its producer also publishes on a shared `/tf` topic,
other listeners can still receive it. Use `shm_only` on direct broadcasters
or isolate the TF topics if those updates should stay on one PC.

## Connections and outages

- Each pair of hosts shares one bidirectional TCP connection. Four hosts
  use six connections. Keep a separate mesh per robot. A fleet rarely
  needs every robot's transform history on every other robot.
- Start hosts in any order. If a peer is offline, the others keep exchanging
  samples. The relay retries connections automatically.
- A new connection sends the latest available sample for each exported
  ring, then live updates. Missed history is never backfilled. A host that
  joins late may need to wait before historical lookups succeed.
- Disconnecting never clears the imported rings. A latest lookup can return
  stale data, and a historical lookup may interpolate across the outage.
  Check timestamps when freshness matters. Keep clocks aligned across PCs
  because the relay preserves the producer's timestamps.
- Use a trusted network. The relay uses plain TCP with no authentication
  or encryption. See [delivery limits](../tf2_shm_relay/README.md#delivery-and-failure-behaviour)
  for queue and ring overruns.
