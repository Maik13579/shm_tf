# How tf2_shm works

Each namespace has one graph owner. Native applications can start the
[standalone server](../tf2_shm_server/README.md) or create a `GraphWriter`
in their own process.

In ROS 2, the listener subscribes to `/tf` and `/tf_static`. It keeps a transform history for each child frame in shared memory. C++ and Python readers on the same host look up transforms directly from those histories.

![ROS publishers feed one listener. Independent C++ and Python readers map the discovery object, frame registry, and histories read-only.](images/shared-memory-flow.svg)

## What the reader shares

- **Discovery** gives the reader the listener’s current instance ID. It has a stable name derived from the ROS domain and the shared-memory namespace.
- **The frame registry** maps names to integer IDs and tells the reader which frames have histories. Readers cache this information locally and refresh it when the registry revision changes.
- **Frame rings** hold transform samples. The reader maps the rings it needs on first use and keeps the mappings for later lookups. Each mapping is read-only.

The listener owns the graph and creates the rings. It normally appends every
sample and can reserve fixed edges whose producers append directly. Native
readers can discover frames and look up transforms without a ROS node or an
executor. [Direct writers](direct-writers.md)

[Transform writers](transform-writers.md) can submit static mounts, new children
and parent changes to the same graph owner. One optional native worker drains all input
queues. The owner serializes graph mutations with the worker. Readers continue
to access their normal mappings.

## Follow a lookup

Suppose a lidar point was recorded at 100 ms and you want to express it in `map`. The point goes from `lidar` into `base_link`, then from `base_link` into `map`. Each child holds the history for its own edge.

![The lidar and base_link histories bracket 100 ms with different samples. The reader interpolates both edges at 100 ms and composes the transforms from lidar to map.](images/lookup-path.svg)

The reader brackets the requested time in each history, interpolates the positions and rotations, and composes the two poses. Cached paths speed up repeated lookups. If a parent changed, the reader follows the parent IDs stored in the samples for the requested time.

- A **latest lookup** finds the newest time that the whole path can supply. Static edges are valid at any time.
- A **two-time lookup** first transforms the point from source to fixed frame at the source time, then from fixed to target at the target time. This is how a moving sensor can express points in its frame at the end of a scan.

## How a ring stores history

Each ring has a fixed capacity. Once it fills, a new sample reuses the oldest slot. The physical slots wrap while the logical sequence numbers keep increasing.

![A four-slot ring wraps in memory while readers still search its samples in time order.](images/ring-buffer.svg)

The reader searches timestamps first and reads the positions and rotations of only the samples it needs. It checks each slot’s version before and after the read so it can retry if the writer overwrote the slot. Dynamic timestamps advance in order. When two dynamic samples have the same timestamp, the first value wins.

Capacity is measured in samples. At the same capacity, a faster publisher leaves a shorter history in seconds. [Choosing ring sizes](ros/listener-configuration.md#choose-a-ring-size)

## What happens while waiting

A timed lookup can sleep when the frame or sample it needs is still missing. The reader captures a notification counter before checking for data. The process publishing an update advances the counter and wakes waiting readers.

![A reader saves a notification counter and checks the history before sleeping. If the writer commits a sample before the reader enters the kernel, the changed counter makes the wait return immediately.](images/wait-for-transform.svg)

After waking, the reader checks the request again with the same deadline. A two-time lookup shares one deadline across both legs. Ordinary successful lookups make no futex calls.

## Restarts and clock changes

| Event               | What the reader sees                                                                                  |
| ------------------- | ----------------------------------------------------------------------------------------------------- |
| Listener restart    | A new instance and registry. Frame handles from the old instance must be resolved again.              |
| Listener crash      | Committed data may remain readable until the lease expires, up to three seconds for the ROS listener. |
| Backward clock jump | A new clock epoch. Dynamic histories clear and static transforms stay available.                      |

Each result uses one listener instance and one clock epoch. Samples from different rings can have been committed at different moments.

[Why these design choices were made](decisions.md) · [Memory layout, atomic ordering, and futex fallback](shared-memory-protocol.md) · [Tracing TF publication and waits](tracing.md)
