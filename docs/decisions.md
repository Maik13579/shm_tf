# Design decisions

This page explains the choices behind the current design. The [architecture guide](architecture.md) follows a lookup, and the [shared memory protocol](shared-memory-protocol.md) explains how readers and the writer coordinate.

## One graph owner and local readers

Assigning a frame ID or changing a parent affects the whole graph. One
``GraphWriter`` serializes those decisions, whether it runs in the ROS
listener, the native server or an application. Readers compute transforms
in their own processes. Adding a reader costs local cache space and lookup
work, but requires no additional history or TF subscriptions.

The owner has a fixed cost even with one reader. A standard TF2 buffer can
be simpler for a single ROS node. The [benchmarks](../shm_tf_benchmarks/docs/benchmarks.md)
compare memory and CPU use as the number of readers grows.

## One writer per ring

For a fixed parent and child, the owner can allocate the ring at startup
and let the producer append directly. A controller can make odometry
visible without waiting for another process to run. The trade-off is that
the producer must know its edge in advance.

A detector might discover a hundred new child names in one image. Giving
it a bounded queue lets the owner validate those names, allocate histories
and publish the new topology together. A separate queue for each producer
keeps one burst from filling another producer's queue. The worker takes up
to 32 samples per queue per turn, so a large batch can span several turns.
All producers still share the graph's frame and memory budgets.

Both paths preserve one writer per ring. Readers use the same search and
validation logic for [all input paths](architecture.md#how-transforms-reach-the-graph).

## A stable discovery name and a registry per instance

Readers start with a prefix, domain ID and namespace. The stable discovery name leads them to the current registry, and the instance ID lets them recognize an obsolete mapping or frame handle after a restart. The registry changes when frames or topology change. Readers refresh their local cache on demand.

An OS-managed lock admits one owner per namespace. Readers check the published instance and online flag. A clean stop or a replacement marks the instance offline. Applications that need fresh data must check timestamps and supervise the owner separately.

## A fixed ring per child frame

Each child owns its history because frames can publish at different rates and need different retention. Fixed capacities keep mapped layouts stable and let the writer reuse old slots. Ordered timestamps allow binary search. Timestamp metadata sits apart from the larger payload so a search touches less memory.

Capacity is a startup choice. Dynamic samples arriving out of order are rejected. Optional preallocation moves ring allocation to owner startup for configured frames and consumes memory even if some of those frames never publish.

A static mount needs only one pose. Giving every small static ring its
own shared-memory object would still use at least one memory page per
mount. Packing several rings into a page lets readers map the page once
while each mount keeps its own version and notification counter.

## Version checks for concurrent reads

Readers check versions around each sample read. The writer can overwrite slots while clients are looking up transforms, and it never waits for a reader to finish. A reader retries when a slot changes during a read. Sustained contention can exhaust its retry budget.

Registry revisions and clock epochs protect lookups across topology changes and clock resets. Different rings can still contribute samples committed at different moments.

## Frame history carries its parent

A child’s current parent is useful for fast path selection. Each sample stores its own parent ID so a lookup from before a reparent follows the earlier graph. A latest lookup uses a common time, and two-time lookups compose two separately timed legs through a fixed frame. A cached path is reused only while its edges are still valid for the query.

## The kernel handles waits

Linux futexes let a waiting reader sleep until data changes. The writer sends a wake after publishing a sample, and each reader manages its own wait. The reader captures the notification counter before checking for data so an update that races with the wait is visible.

Each accepted sample pays for a wake syscall. Where the kernel or container supports waiting on a single counter only, a lookup may notice a restart at its deadline. Local cancellation still wakes the caller immediately. [Futex protocol and fallback](shared-memory-protocol.md#lookup-and-waiting)
