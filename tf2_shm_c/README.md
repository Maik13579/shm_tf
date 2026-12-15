# tf2_shm_c

[Getting started with native C](../docs/native/c.md)

Read and publish transforms from a C program on Linux. A C reader can use
history produced by the ROS listener or by a standalone C, C++, Python, or Rust writer.
The installed public header is `<tf2_shm_c/tf2_shm.h>`.
[Standalone C guide and Python integration example](../docs/native/c.md)

## API reference

The [C API reference](../docs/api/c.md) includes two-time queries, batched
point transformations, graph inspection and polling asynchronous results.
The [Rust crate](../tf2_shm_rust/README.md) uses this same C library.

A pose contains a timestamp in nanoseconds, a translation in meters, and a
quaternion in XYZW order. Lookups return the pose that maps points from the
source frame into the target frame. Timestamp zero requests the latest
transform. Timeout zero checks immediately.

Readers can share a buffer across threads. Call `tf2_shm_buffer_stop()` to
wake a pending lookup and wait for callers to finish before destroying the
buffer. Serialize calls on each writer handle.
