# Design decisions

This page explains the choices behind the current design. The [architecture guide](architecture.md) follows a lookup, and the [shared memory protocol](shared-memory-protocol.md) explains how readers and the writer coordinate.

## One ROS listener and local readers

The listener handles ROS subscriptions, transform history and diagnostics once per graph. Clients can read the same histories directly. This saves CPU and memory when many local processes need the same data. The native C++ library handles discovery and lookup, and Python calls it through bindings. ROS message conversion and async integration live in optional wrappers.

The listener adds a fixed cost, and readers need access to the same host’s shared memory. A standard TF2 buffer can be a better fit for a few clients or for an application that writes transforms directly. The TF2 action server can share a history across hosts. [Benchmark comparisons](../tf2_shm_benchmarks/docs/benchmarks.md)

## A stable discovery name and a registry per instance

Readers start with a domain and namespace. The stable discovery name leads them to the current registry, and the instance ID lets them recognize an obsolete mapping or frame handle after a restart. The registry changes when frames or topology change. Readers refresh their local cache on demand.

An OS-managed lock establishes sole listener ownership of a namespace at startup. The listener also refreshes a liveness deadline so readers can report a crashed writer as unavailable. Until that deadline expires, a reader may still use committed samples from the old instance.

## A fixed ring per child frame

Each child owns its history because frames can publish at different rates and need different retention. Fixed capacities keep mapped layouts stable and let the writer reuse old slots. Ordered timestamps allow binary search. Timestamp metadata sits apart from the larger payload so a search touches less memory.

Capacity is a startup choice. Dynamic samples arriving out of order are rejected. Optional preallocation moves ring allocation to listener startup for configured frames and consumes memory even if some of those frames never publish.

## Version checks for concurrent reads

Readers check versions around each sample read. The writer can overwrite slots while clients are looking up transforms, and it never waits for a reader to finish. A reader retries when a slot changes during a read. Sustained contention can exhaust its retry budget.

Registry revisions and clock epochs protect lookups across topology changes and clock resets. Different rings can still contribute samples committed at different moments.

## Frame history carries its parent

A child’s current parent is useful for fast path selection. Each sample stores its own parent ID so a lookup from before a reparent follows the earlier graph. A latest lookup uses a common time, and two-time lookups compose two separately timed legs through a fixed frame. A cached path is reused only while its edges are still valid for the query.

## The kernel handles waits

Linux futexes let a waiting reader sleep until data changes. The writer sends a wake after publishing a sample, and each reader manages its own wait. The reader captures the notification counter before checking for data so an update that races with the wait is visible.

Each accepted sample pays for a wake syscall. Where the kernel or container supports waiting on a single counter only, a lookup may notice a crash or restart at its deadline. Local cancellation still wakes the caller immediately. [Futex protocol and fallback](shared-memory-protocol.md#lookup-and-waiting)
