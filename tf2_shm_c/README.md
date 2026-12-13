# tf2_shm_c

[Getting started with native C](../docs/standalone-c.md)

Read and publish transforms from a C program on Linux. A C reader can use
history produced by the ROS listener or by a standalone C, C++, or Python writer.
The installed public header is `<tf2_shm_c/tf2_shm.h>`.
[Standalone C guide and Python integration example](../docs/standalone-c.md)

## API at a glance

| API                            | Purpose                                            |
| ------------------------------ | -------------------------------------------------- |
| `tf2_shm_buffer_open`          | Create a read-only client for a namespace.         |
| `tf2_shm_lookup`               | Look up a pose, with an optional timeout.          |
| `tf2_shm_buffer_stop`          | Stop the client and wake its pending lookups.      |
| `tf2_shm_buffer_destroy`       | Release the client after its callers finish.       |
| `tf2_shm_writer_open`          | Acquire exclusive writer ownership of a namespace. |
| `tf2_shm_writer_insert`        | Publish a static or dynamic pose.                  |
| `tf2_shm_writer_open_with_direct_edges` | Own a namespace and reserve fixed dynamic edges. |
| `tf2_shm_ring_writer_open`     | Claim a reserved edge.                             |
| `tf2_shm_ring_writer_insert`   | Append a pose to a claimed ring.                   |
| `tf2_shm_ring_writer_destroy`  | Release a ring claim.                             |
| `tf2_shm_writer_heartbeat`     | Renew the writer's lease, including while idle.    |
| `tf2_shm_writer_reset`         | Clear dynamic history and preserve static poses.   |
| `tf2_shm_writer_destroy`       | Release writer ownership and wake readers.         |
| `tf2_shm_status_string`        | Describe the status returned by an operation.      |

A pose contains a timestamp in nanoseconds, a translation in meters, and a
quaternion in XYZW order. Lookups return the pose that maps points from the
source frame into the target frame. Timestamp zero requests the latest
transform. Timeout zero checks immediately.

Readers can share a buffer across threads. Call `tf2_shm_buffer_stop()` to
wake a pending lookup and wait for callers to finish before destroying the
buffer. Serialize calls on each writer handle.
