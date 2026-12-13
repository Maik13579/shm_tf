# tf2_shm_c

[Getting started with native C](../docs/standalone-c.md)

Read and publish transforms from a C program on Linux. A C reader can use
history produced by the ROS listener or by a standalone C, C++, or Python writer.
The installed public header is `<tf2_shm_c/tf2_shm.h>`.
[Standalone C guide and Python integration example](../docs/standalone-c.md)

## API reference

[C API reference](../docs/api/c.md)

A pose contains a timestamp in nanoseconds, a translation in meters, and a
quaternion in XYZW order. Lookups return the pose that maps points from the
source frame into the target frame. Timestamp zero requests the latest
transform. Timeout zero checks immediately.

Readers can share a buffer across threads. Call `tf2_shm_buffer_stop()` to
wake a pending lookup and wait for callers to finish before destroying the
buffer. Serialize calls on each writer handle.
