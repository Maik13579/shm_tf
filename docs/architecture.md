# How tf2_shm works

On one Linux host, processes share a frame tree and a history for each child
frame. **One graph owner** assigns frame IDs, allocates storage and decides
who can write each child. **Each reader computes its own lookups** from
read-only mappings. A lookup works the same way whether a sample arrived
over ROS, through a queue or directly from a controller.

[Write paths](#how-transforms-reach-the-graph) · [Lookup example](#follow-a-lookup) · [Waiting](#what-happens-while-waiting) · [Multiple PCs](#one-robot-with-multiple-pcs) · [Restarts](#restarts-and-clock-changes)

## Who owns the graph?

Choose one owner for each combination of shared-memory prefix, domain ID
and namespace. All participants need access to the same `/dev/shm` mount.

| Owner | Where to use it | Who maintains the heartbeat? |
| --- | --- | --- |
| [ROS 2 listener](ros/README.md) | Collect `/tf` and `/tf_static` alongside native producers. | The listener |
| [Native server](../tf2_shm_server/README.md) | Start a graph from YAML without ROS or a custom application. | The server |
| [Embedded GraphWriter](api/cpp.md#graph-writer) | Manage the graph inside an application that supplies transforms. | The application calls `heartbeat()`, even when idle. |

All three use the same native `GraphWriter`. They can load [fixed mounts from
models](model-loaders.md), reserve rings for direct writers and accept
queued updates. A client that only reads transforms opens a buffer.

## How transforms reach the graph

![Localization sends transforms to the graph owner. The owner's worker drains a detector queue. A controller writes directly into a reserved ring. All histories are visible to the same readers.](images/write-paths.svg)

**Owner input.** A localization node publishes `map → odom` on `/tf`.
The [ROS listener](images/shared-memory-flow.svg) inserts each update into
the graph. An embedded application can call `GraphWriter::insert()` itself.
The owner creates the history on demand and records parent changes.

**Queued input.** A detector discovers `camera → tag_42`. It claims a named
[TransformWriter](transform-writers.md) queue whose child prefixes include
`tag_`. One worker in the owner process drains all configured queues. It can
register new children, change parents and store static or dynamic transforms.

A successful enqueue confirms submission. The owner still checks
ownership, timestamp order and capacity for each sample. A batch must fit
in the queue as a whole, but its members can become visible separately.
With no queues configured, the owner starts no queue worker.

**Direct input.** A controller knows that `base_link` always has parent
`odom`. The owner publishes an empty ring at startup. The controller claims
it with a [DirectRingWriter](direct-writers.md) and appends each pose itself.
An accepted sample is visible immediately. This skips ROS delivery and
worker scheduling. The pose can change on every update.

Each queue or direct ring has one producer at a time. The listener ignores
reserved children on both TF topics, even while the producer is offline.
This lets a direct writer also publish on `/tf` for standard TF2 consumers.

## Follow a lookup

A lidar recorded a point at **350 ms**. To place it in `map`, ask for
`map` as the target and `lidar` as the source at the scan timestamp.

![The odom ring covers 100 to 400 ms and the base_link ring covers 260 to 400 ms. The two static mounts are valid at any time.](images/frame-histories.svg)

Each numbered box stands for a transform sample, labelled with its timestamp
in milliseconds. Read the tree from the sensor back toward the root.

1. **Lidar to base.** Use the fixed `lidar` mount on `base_link`.
2. **Base to odometry.** Read the `base_link` ring. The robot pose at 350 ms
   is halfway between its samples at 340 and 360 ms.
3. **Odometry to map.** Read the `odom` ring. Interpolate between 300 and
   400 ms, then compose all three transforms.

The reader interpolates translation and rotation for each moving edge at
the same time. This also works for a [sensor on a moving joint](images/lookup-path.svg). Each sample stores its parent ID. If two samples bracket a
parent change, the reader uses the older sample up to the change and follows
its parent for that part of the history.

| Request for the same path | Result with the histories above |
| --- | --- |
| 250 ms | Too old. The oldest retained `base_link` sample is at 260 ms. |
| Latest | 400 ms, the newest time shared by both dynamic edges. If only `base_link` advances to 420 ms, the common time stays at 400 ms. |
| 410 ms | Both dynamic edges need newer samples. The caller can supply a timeout. |

A **two-time lookup** uses a fixed frame between the two legs. For example,
to express a point from an earlier scan in the robot's current frame, first
transform it into `map` at the scan time, then into `base_link` at the later time.

## What the reader shares

On first use, the buffer reads the **discovery object** to find the active
owner instance. Its **registry** maps frame names to IDs, parents and
history locations. The reader maps the histories it needs on demand.
[Matching buffers in one process](../tf2_shm_core/README.md#reuse-a-path) can share
these mappings, a local registry snapshot and cached paths.

| What changed? | What a reader does on its next lookup |
| --- | --- |
| A pose arrived with the same parent | Read the new sample. The registry revision stays the same. |
| Only new frames were appended | Import the new descriptors and retain cached paths. |
| An existing child changed parent | Check descriptor versions and reuse paths whose parents and mappings still match. |

This distinction matters for monitoring. Use ``waitForGraphChange()`` to detect
a new tag or a parent change. To follow the robot's motion, use
``waitForTransformChange()``. See the [C++ buffer API](api/cpp.md).

## How a ring stores history

Dynamic rings reject out-of-order samples. A full ring reuses the oldest
slot. Sequence numbers keep increasing as the physical slots wrap.

![A four-slot ring wraps in memory while readers still search its samples in time order.](images/ring-buffer.svg)

At a steady rate, a full ring spans `(capacity − 1) / rate` seconds. In the
example, four slots at 10 Hz cover 300 ms, while eight slots at 50 Hz cover
140 ms. [Size each ring](ros/listener-configuration.md#choose-a-ring-size)
for the oldest observation the application needs. Queue capacity separately
limits how many observations can await insertion.

Readers search timestamps before loading the poses they need. Each slot
has a version so readers can detect an overwrite and retry.

Static children share memory pages. Each has one pose valid at every query
time, so replacing a mount also changes the value used for older lookups.

## What happens while waiting

A successful local lookup needs no executor or futex wait. For a timed
lookup the reader observes notification counters before checking availability.
A missing frame can require a registry update. A future timestamp can require
a new ring sample. A wake tells the reader to check the whole path again.

![The listener commits a sample just before the reader sleeps. The changed notification counter makes the wait return immediately.](images/wait-for-transform.svg)

The timeout uses elapsed monotonic time, even while simulation time is
paused. Both legs of a two-time lookup share one deadline. For asynchronous
requests, see [ROS callback and executor behavior](ros/README.md#local-or-remote-lookups).

## One robot with multiple PCs

If several computers need local lookups, run an owner and a
[relay](../tf2_shm_relay/README.md) on each. Each pair of relays shares one
bidirectional TCP connection. The relays copy selected dynamic samples
between independent graphs.

![The control PC exports odometry to a direct ring. The perception PC sends tag observations back through a queue. Both PCs load the fixed camera mount.](images/relay-paths.svg)

With these three edges, either PC can look up `tag_42` in `odom` locally.
Each PC sizes its own histories. A disconnected peer's last samples remain
readable and can become stale. On reconnect the relay sends the latest
sample for each export and continues with live updates. It skips the
intervening history. [Distributed configuration](distributed.md) · [Two-PC example](examples/README.md)

A node that cannot map shared memory can use the [ROS service client](../tf2_shm_client/README.md).
A lookup provider reads the graph on its behalf. Each request incurs a
service round trip and the client keeps no local transform history.

## Restarts and clock changes

| Event | Effect |
| --- | --- |
| A producer exits | Its claim becomes available when the last descriptor closes. The graph keeps committed history. |
| The graph owner stops | Readers can attach to the replacement instance. Resolve frame handles again, reopen writer handles and resubmit producer-supplied static mounts. |
| The owner crashes | Committed samples may remain readable until the heartbeat lease expires, up to three seconds for the ROS listener. |
| The owner resets its clock epoch | Dynamic histories clear. Committed static transforms survive. Pending queue entries from the old epoch can be discarded. |

A lookup uses one graph instance and clock epoch. Different rings can
contribute samples committed at different moments.

[Design decisions](decisions.md) · [Memory layout and synchronization](shared-memory-protocol.md) · [Tracing](tracing.md)
