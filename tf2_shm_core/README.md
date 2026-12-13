# tf2_shm_core

[Getting started with native C++](../docs/standalone-cpp.md)

Use `tf2_shm::Buffer` to read transforms from shared memory in C++. The library also provides `GraphWriter` for applications that publish transforms directly. Both work without a ROS node or context.

[Standalone C++ installation and examples](../docs/standalone-cpp.md)

## Read a transform

A lookup takes the **target** frame first and the **source** frame second. The returned pose maps a point from the source into the target. Times are signed nanoseconds. Use zero for the latest time shared by the frames in the path.

An unset domain ID uses `ROS_DOMAIN_ID`, then defaults to zero. Set `options.domain_id` to select a domain explicitly.

```cpp
#include <chrono>
#include <tf2_shm_core/buffer.hpp>

tf2_shm::BufferOptions options;
options.domain_id = 7;
options.shm_namespace = "robot_a";
tf2_shm::Buffer buffer(options);

const auto result = buffer.lookupTransform("map", "lidar", 0, std::chrono::milliseconds(100));
if (result) {
  const Eigen::Vector3d in_lidar(1.0, 0.0, 0.0);
  const Eigen::Vector3d in_map = result.pose.apply(in_lidar);
}
```

If the lookup fails, `tf2_shm::describe(result.status)` gives the reason. A past timestamp may have dropped out of the ring. A future timestamp can succeed if a sample arrives before the timeout. Timeouts use the local monotonic clock. Omit the timeout for an immediate lookup.

## API at a glance

| API                                                 | Use it to                                                                                |
| --------------------------------------------------- | ---------------------------------------------------------------------------------------- |
| `Buffer::lookupTransform`, `canTransform`           | Look up or check one time, or two times through a fixed frame.                           |
| `lookupMatrix`, `lookupVelocity`                    | Return a homogeneous matrix or estimate linear and angular velocity from retained poses. |
| `getFrameId`, `preload`, `prepare`                  | Resolve a frame handle, map its ring, or cache a path.                                   |
| `batch`                                             | Produce matrices or transform XYZ arrays, with an optional fixed reference frame.        |
| `frameHistory`, `getParent`, `frameChain`           | Inspect retained time bounds, a historical parent, or the frames along a path.           |
| `bufferInfo`, `frameTopology`                       | Read listener counts or current parent relationships from the registry.                  |
| `waitForGraphChange`                                | Wait for a new listener instance or registry revision.                                    |
| `clearCache`, `close`                               | Forget local mappings or stop this reader.                                               |
| `GraphWriter::insert`, `heartbeat`, `reset`, `stop` | Supply transform data and control the writer’s lifecycle.                                |

The [ROS C++ wrapper](../tf2_shm_ros/README.md#api-at-a-glance) also accepts ROS time types and returns `TransformStamped`.

## Wait for a graph change

```cpp
tf2_shm::Buffer::GraphVersion version;
if (buffer.waitForGraphChange({}, version, std::chrono::seconds(2)) == tf2_shm::Status::ok) {
  const auto status = buffer.waitForGraphChange(version, version, std::chrono::seconds(10));
  if (status == tf2_shm::Status::ok) {
    std::vector<tf2_shm::FrameInfo> frames;
    buffer.frameTopology(frames);
  }
}
```

An empty version waits for the first available graph. In subsequent calls, use
the version returned by the previous successful wait. Ordinary samples leave
the registry revision unchanged. New frames, reparenting, and clock resets can
advance it. One successful wait can cover several registry updates.

A zero timeout checks immediately. A wait returns `Status::timeout` if no
change is observed by the deadline, or `Status::stopped` if the observed
listener goes offline or the buffer closes. Pass a `Cancellation` pointer to
cancel one wait from another thread. A crashed listener or a restart on the
single-futex fallback can be detected when the wait reaches its deadline.

## Reuse a path

For repeated lookups, you can resolve frame names once with `getFrameId()`. Optional `prepare()` maps the rings and caches the current path. The reader still checks parent IDs during historical lookups. Refresh the handles after a listener restart if a lookup reports `Status::stale_handle`.

```cpp
const auto map = buffer.getFrameId("map");
const auto lidar = buffer.getFrameId("lidar");
if (map && lidar && buffer.prepare(map, lidar) == tf2_shm::Status::ok) {
  const auto transform = buffer.lookupMatrix(map, lidar, 0);
  if (transform) {
    const auto & matrix = transform.matrix;
  }
}
```

`preload(handle)` opens one frame’s ring. `eager_mapping` loads all known rings when the client imports the registry. `prefault` asks Linux to populate pages when the reader maps them. Multiple threads can share a `Buffer` and must finish using it before destruction.

By default, buffers in the same process share their local graph snapshot, cached
paths, and ring mappings when their effective domain, namespace, prefix, and
reader options match. Each buffer keeps its own waits and shutdown state.
`clearCache()` evicts the local cache for all buffers using that backend.
Set `options.use_shared_backend = false` before constructing a buffer to give
it its own cache. It still reads the same transform history.

## Look up two different times

This example maps the `lidar` frame at `source_time_ns` into `base_link` at `target_time_ns`, using `map` as the fixed reference.

```cpp
const auto result = buffer.lookupTransform(
  "base_link", target_time_ns, "lidar", source_time_ns, "map");
```

`batch()` applies the same idea to arrays. Pass a timestamp per point and a contiguous XYZ input and output to transform points. Omit the input points to receive row-major matrices, with 16 doubles per timestamp. The result reports how many entries were written before any error.

## Publish from native C++

Use one `GraphWriter` per domain and namespace. Serialize calls to it. This example publishes two translation samples for an interpolation test.

```cpp
tf2_shm::WriterOptions writer_options;
writer_options.shm_namespace = "native_demo";
writer_options.default_capacity = 128;
tf2_shm::GraphWriter writer(writer_options);

tf2_shm::Pose pose;
writer.insert("map", "lidar", 100, pose);
pose.translation.x() = 2.0;
writer.insert("map", "lidar", 200, pose);

tf2_shm::BufferOptions reader_options;
reader_options.shm_namespace = "native_demo";
tf2_shm::Buffer reader(reader_options);
const auto middle = reader.lookupTransform("map", "lidar", 150);
// On success, middle.pose.translation.x() is 1.0.
```

A long-running native writer must call `heartbeat()` before its lease expires, including when input is idle. Call `reset()` for a confirmed backward jump in the timestamp source. Dynamic histories clear and static transforms stay available. [Registry, rings, and waits](../docs/architecture.md)
