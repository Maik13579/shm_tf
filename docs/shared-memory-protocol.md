# Shared memory protocol

For a walkthrough of a lookup, see [the architecture guide](architecture.md).

## Discovery and ownership

The default base is `/shm_tf_<domain_id>_<namespace>`. A custom prefix is length-encoded in the base to keep distinct configurations distinct. The stable files are `<base>_discovery` and `<base>_lease`. Per-instance names append a 16-digit random hexadecimal ID and `_registry`, `_frame_<id>` for a dynamic ring, or `_static_<page>` for a page of static rings.

The writer holds an exclusive nonblocking `flock(LOCK_EX)` on the distinct lease object. The OS releases that lock when the last owner descriptor closes. The lock is used at startup and held until teardown. Readers never open the lease. Future writes and lookups do not acquire it. On first startup the writer initializes a temporary discovery inode and atomically links it to the stable name. Subsequent writers map the existing discovery inode. They initialize a new registry before release-storing the instance token in discovery. One 64-bit atomic contains the instance ID and its online bit. The separate notification counter is advanced after publication.

Normal shutdown clears the online bit and notifies discovery, registry and ring waiters before releasing the instance objects. If the writer dies, the next writer acquires the lease and marks the previous instance offline, then reclaims its shared memory names before allocating the new registry. It publishes the new instance after its initial registry and any configured reservations are ready. The OS retains any obsolete inodes with outstanding mappings. Map validation is based on the discovery token, irrespective of whether a file has been unlinked. The stable discovery and lease files intentionally persist. Remove them only when the namespace is retired and every client and listener using it has exited. An ABI-incompatible stable object is rejected explicitly. Select a different namespace for a migration that must coexist with existing users.

An online bit can survive a crash. Each registry publishes a monotonic liveness deadline. The ROS listener refreshes it every 500 ms with a 3 s lease. A standalone `GraphWriter` application calls `heartbeat()` before its configured lease expires, including while idle. After expiry clients report listener unavailability even if a ring still contains samples. Reads may return committed history during the bounded lease window after a crash. Linux clients use the same monotonic clock domain as the writer. Prepared lookups use the platform's vDSO clock path on the supported Linux targets.

## ABI and registry publication

The supported ABI is native-endian, IEEE 754 double on Linux x86-64 and ARM64, using address-independent lock-free scalar atomics as implemented by GCC or Clang on these targets. C++ does not itself specify interprocess synchronization across independently mapped address spaces. The library asserts sizes, alignments, and lock-free atomics at compile time. Shared futex words use an aligned 32-bit atomic representation. The writer builds all objects in place. Client mappings use `O_RDONLY`, `PROT_READ` and `MAP_SHARED`. The mapped files contain no pointers or allocator state. All attached files are checked against the expected ABI and layout.

| Object    | Layout                                                                                                                                   |
| --------- | ---------------------------------------------------------------------------------------------------------------------------------------- |
| Discovery | One 64-byte header                                                                                                                       |
| Registry  | One 64-byte header, followed by 320-byte aligned descriptors. Index zero is reserved                                                     |
| Ring      | One 64-byte header, 16 bytes of timestamp and version metadata per slot, padding to 64-byte alignment, then 64 bytes of payload per slot |
| Direct writer controls | One 64-byte header and a 12-byte entry per reserved direct edge in `<instance>_direct`. Present only when direct writers are configured. |
| Transform input control | Optional `<instance>_queues` holds a reset generation, reserved bytes and a shared notification word. |
| Transform input queue | `<instance>_queue_<name>` holds a 128-byte header and a power of two 592-byte slots. |
| Static page | One host page containing as many 192-byte, one-sample rings as fit.                                                         |

Descriptors are indexed by stable 32-bit frame ID. Each frame name is immutable after publication and limited to 255 bytes. Descriptor fields that may change are atomic. Zero capacity means no client-visible ring. When startup reservations are enabled, the writer publishes the configured frame names with zero capacity in the initial registry. The first accepted sample publishes the ring with its final mode and capacity. If the first sample is static, the writer releases the unpublished dynamic reservation and assigns a slot on a static page. The descriptor's one-based static slot identifies the page and offset. Each static ring keeps its own sequence and futex word. Matching client buffers share the read-only page mapping for all rings they use on that page.

Static pages and the append-only refresh marker use per-instance registry ABI 2. Clients validate the registry ABI before reading descriptors. The stable discovery object uses its own ABI, so restarting the listener can publish a new registry in the same namespace.

During a registry transaction the writer sets the revision odd, issues a release fence, and changes descriptors and their last-modified versions. A release store to the count publishes new immutable names. A release store of the next even revision commits the transaction. A reader starts on an even revision, acquires the count before reading immutable names, loads the descriptor atomics, issues an acquire fence and rechecks the revision. Observing any field from a concurrent transaction makes its opening odd revision visible to the final validation. A clock reset and any reparenting are transacted before exposing a changed history. Ordinary appends and static value replacements leave the registry untouched. Registry revision and clock epoch are rechecked around a whole lookup, including both legs of a temporal lookup.

A writer batch publishes all accepted descriptor changes in one registry transaction. New rings can be filled before their descriptors are visible. Before changing the parent in an already published ring, the writer opens the transaction so readers cannot use the old graph with the new parent. Each ring still publishes and signals its own samples.

Clients import descriptor changes on demand into immutable local snapshots. A refresh copies a compact index of frame IDs and references to blocks of 32 frames. It copies a block only when adding or changing a frame in it. The name index compares names in the frame blocks and grows when more than half of its slots would be occupied.

The registry records the most recent revision that modified an existing descriptor. After append-only revisions, readers import only the new descriptors and share the path cache. After an existing descriptor changes, readers scan descriptor versions and retain only paths whose parents and mappings still match. Active calls retain their snapshot. On restart clients attach the new registry and discard the obsolete local graph when active calls release it. Handles contain the instance ID.

Automatic path caching holds up to four paths in each of 32 buckets. A lookup can still traverse the graph when a bucket fills. Explicit `prepare` calls can cache additional pairs, so memory use grows with the number of distinct pairs an application prepares. Prepare frequently used pairs and use ordinary lookups for one-off queries.

## Ring publication and search

Logical sequences start at one and fit in 63 bits. The low bit of each slot version marks a write in progress. The writer reserves a slot by storing the odd version, issues a release fence, stores the atomic timestamp and payload, and release-stores the even version and the ring's latest sequence. A reset advances the lower sequence bound and increments the registry clock epoch. It preserves static data and never reuses sequence numbers. The ring rejects appends at sequence exhaustion.

A reader loads the expected committed version with acquire semantics, copies the required relaxed atomic fields, issues an acquire fence and checks the version again. If it observed any field from a later write, the release and acquire fences synchronize through that atomic field. The initial busy store happens before the final version check, which can no longer read the earlier version. This works even if the accessing cores have weak hardware ordering. Timestamp searches use the same protocol and touch only metadata until a bracket is found. They inspect a configurable number of recent slots before binary search. Sorted batches reuse validated interval sequence bounds. Payload reads are validated again and retries are bounded.

A writer crash during insertion can leave one slot odd. Readers reject that slot. Other committed slots are safe to read while the lease remains live and the surrounding registry transaction is stable. A crash with an odd registry revision prevents lookups until a new instance is seen or the lease expires.

For a delegated edge, the graph owner publishes the descriptor and empty ring
together at startup. An instance-scoped control object records which rings can
be claimed and guards appends during resets. The producer holds an exclusive
`flock` on its ring descriptor, restores the append position from the shared
head, and uses an atomic increment to notify readers because the owner can
also signal the ring. On reset, the owner closes the append gates and drains
in-flight writes before advancing the epoch. A closed gate causes appends to
return busy while the instance remains online.

## Lookup and waiting

The graph cheaply validates cached paths using the parent ID in each sample. Historical reparenting falls back to bounded ancestor traversal. Static chain aggregates validate all participating sequences. Pose composition uses quaternions and vector rotation. A two-time query evaluates source-to-fixed followed by fixed-to-target, carries the second leg's timestamp, and retries both legs together after a relevant wake. Batches compute a constant second leg once and use direct vector transformations for deskew.

The writer release-stores a new 32-bit notification counter value and calls shared `FUTEX_WAKE` with `INT_MAX` for every accepted sample and registry transaction. The reader observes counters before testing availability. An intervening notification causes the wait syscall to return a mismatch or wakes an already-enqueued reader. Interrupts and spurious wakes retry the full predicate. A single monotonic deadline bounds the entire operation. The notification counter may wrap. Logical sample and registry validation use separate 64-bit versions.

When available, `futex_waitv()` waits on the discovery, registry, missing ring and process-local cancellation words together. On unsupported or blocked kernels, the client uses `FUTEX_WAIT_BITSET` on the ring for future samples, registry for a missing frame or disconnected chain, or discovery when the listener is offline. The writer also wakes old-kernel ring waiters on registry changes and graceful stop. A crash cannot notify anyone. With the single-counter fallback, a client waiting on an obsolete registry or ring can discover a restarted listener at the deadline. The single-counter fallback uses a temporary helper to bridge the futex into a local event descriptor. The caller waits in `poll()` for either a futex result or a local cancellation event. This supports cancellation and shutdown without polling for data. Unknown frames on an unopened namespace use an inotify directory watch until the stable discovery inode is linked. This one-time startup wait also has a deadline. Neither path periodically polls. Ordinary lookups use no futex syscalls. [Linux futex vector wait](https://cdn.kernel.org/doc/html/latest/userspace-api/futex2.html)

The transform watcher collects notifications before reading its path and
revalidates the result after a wake. It watches the discovery and registry
counters as well as the rings it reads. When vector futex waits are unavailable
or the chain exceeds the kernel's vector limit, temporary helpers relay the
shared counters into one interruptible wait.

## TF2 behavior

Incoming frame IDs must be nonempty and cannot start with a slash. Quaternions within TF2's near-unit tolerance are normalized once. A static edge is valid at every query time and may be updated. Switching a child between static and dynamic publication is rejected. Dynamic stamps are append-only, with exact duplicates ignored and conflicting equal timestamps rejected. History is sized in samples, so retained seconds depend on publish rate. Confirmed backward ROS clock jumps and ROS clock source changes advance the epoch and clear dynamic histories. While simulation time is active, the listener can reject samples beyond the configured future tolerance. The sample timestamp alone cannot identify packets from a previous epoch that fall inside this tolerance. Independent rings do not provide a single atomic timestamp snapshot across publishers. Traversal enforces a configured depth bound and rejects cycles encountered while resolving ancestry. Identity lookups require a known frame. Offset-point velocity uses the rigid-body term `angular × offset`, expressed in the requested reference axes. This can differ from upstream TF2 versions that multiply those vectors component-wise.

The ROS layer implements synchronous and asynchronous TF2 buffer interfaces. A pending async request adds a process-local futex and an event descriptor so cancellation can interrupt both a transform wait and the initial discovery wait. The optional ROS executor handoff runs the callback after the native wait finishes. Synchronous Python checks for signals before sleeping and when the wait is interrupted. The ROS C++ wrapper releases its pending lookups on context shutdown. The listener alone subscribes to TF and publishes diagnostics. [ROS 2 Jazzy TF2 documentation](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Tf2.html)

## Optional input queues

A lifetime file lock admits one producer per named queue. Each queue is
single-producer, single-consumer. Each 592-byte slot has a one-byte static
flag. The queue magic identifies the expected slot layout.
The producer fills slots before publishing
the new head with release ordering. The owner acquires that head, reads at
most 32 samples and releases the tail before the producer can reuse them.
The owner rotates the starting queue between scans. It observes one shared
futex before scanning, so submissions racing the transition to sleep are
visible. A 250 ms idle deadline recovers published batches if a producer dies
before notifying. No queue objects or worker exist by default.

Reset changes the even generation to odd while clearing dynamic histories,
then publishes the next even generation. The owner rejects stale slots even
if reset raced a producer's final store. Queue objects belong to an owner
instance. A replacement owner creates fresh objects. Readers keep the same
registry and ring layout. Rebuild C++ dependents because the writer options,
writer class layout and statistics return type changed.
