# shm_tf_client

**Use this client only when your node cannot access the listener's shared memory.**
Typical examples are nodes on another machine or in a container with a separate
shared-memory mount.

If your node has direct access, use the [direct buffer](../docs/ros/README.md)
even for occasional lookups. It avoids a service round trip and uses less CPU
in both C++ and Python. See the [benchmark](#benchmark).

The C++ and Python service clients use your existing ROS node and executor.
They never open shared memory or subscribe to `/tf` or `/tf_static`.

## Setup

On the Linux host, start the listener and lookup provider in separate terminals
with the ROS workspace sourced.

```bash
ros2 run shm_tf_ros shm_tf_listener
```

```bash
ros2 run shm_tf_ros shm_tf_lookup_provider
```

The listener owns the graph and its history. The optional provider reads that
graph through one buffer. It needs the same ROS domain, shared-memory mount,
prefix and namespace as the listener. It can also run as the
`shm_tf_ros::LookupProvider` component in an existing container.

On the client host, build just the two portable packages in a ROS 2 workspace.

```bash
colcon build --packages-up-to shm_tf_client
```

Source the workspace and check that the client can discover the provider's
[services](../shm_tf_interfaces/README.md). The client has no Linux-specific
or native shm_tf dependency.

## C++

Add `<depend>shm_tf_client</depend>` to your package manifest.

```cmake
find_package(shm_tf_client REQUIRED)
target_link_libraries(my_node PRIVATE shm_tf_client::shm_tf_client)
```

Keep one client for the lifetime of your node. For example, inside a node class
with a `std::unique_ptr<shm_tf_client::BufferClient> tf_` member, initialize it
with `tf_ = std::make_unique<shm_tf_client::BufferClient>(this);`.
In a subscription callback, submit the request and return.

```cpp
#include <shm_tf_client/buffer_client.hpp>
using namespace std::chrono_literals;

// After discovery, e.g. tf_->waitForServer(2s) during setup
auto future = tf_->waitForTransform("map", "base_link", tf2::TimePointZero, 100ms,
  [](const tf2_ros::TransformStampedFuture & result) {
    try {
      const auto & transform = result.get();
      // Use transform here.
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN(rclcpp::get_logger("lookup"), "%s", error.what());
    }
  });
```

When the executor is spinning on another thread, blocking calls are also available.

```cpp
auto latest = tf_->lookupTransform("map", "base_link", tf2::TimePointZero, 100ms);
auto past = tf_->lookupTransform("base_link", now, "camera", now - 1s, "odom", 100ms);
std::string reason;
bool ready = tf_->canTransform("map", "base_link", tf2::TimePointZero, 0ms, &reason);
```

Here `now` is a `tf2::TimePoint`. All three methods also accept rclcpp time and
duration types. `waitForTransform` accepts the same two-time arguments followed
by an optional callback. Call `tf_->cancel(future)` to suppress a pending
callback. The client implements `tf2_ros::BufferInterface` and
`tf2_ros::AsyncBufferInterface`, including the inherited `transform` helpers.

## Python

Use `<exec_depend>shm_tf_client</exec_depend>`. This complete example spins
the supplied node while the service response is outstanding.

```python
import rclpy
from rclpy.time import Time
from shm_tf_client import BufferClient

rclpy.init()
node = rclpy.create_node('tf_example')
try:
    with BufferClient(node) as buffer:
        if not buffer.wait_for_server(2.0):
            raise RuntimeError('Lookup provider unavailable')
        future = buffer.lookup_transform_async('map', 'base_link', Time(), timeout=0.1)
        rclpy.spin_until_future_complete(node, future)
        print(future.result())
finally:
    node.destroy_node()
    rclpy.shutdown()
```

Inside a ROS coroutine, use `await buffer.lookup_transform_async(...)`.
The returned rclpy future supports `cancel()` and `add_done_callback()`.
`wait_for_transform_async` and `wait_for_transform_full_async` are aliases
of the corresponding async lookups. The default async wait is five seconds.

With the node spinning elsewhere, use `lookup_transform`, `lookup_transform_full`,
`can_transform`, or `can_transform_full`. Full calls take
`(target_frame, target_time, source_frame, source_time, fixed_frame, timeout)`.
Use ROS time objects or message stamps. Timeouts accept seconds or a ROS duration.
The inherited `transform` and `transform_full` helpers use TF2's registered conversions.

## Execution and timeouts

- Pass the provider node name as the second constructor argument. The default
  `shm_tf_lookup_provider` is relative to the client's ROS namespace.
  Use an absolute name such as `/robot/shm_tf_lookup_provider` across namespaces.
- Time zero requests the latest transform. Blocking lookups default to zero
  timeout, so the provider checks once. The service round trip still takes time.
- Transform timestamps follow the publisher's clock. Deadlines use steady time,
  even with a paused simulation. At 0.1× speed, a 100 ms timeout allows about
  10 ms of simulation progress. Enable `use_sim_time` on the listener and provider
  for replay. A backward clock jump interrupts pending provider requests.
- The provider sends ready results immediately. Missing data can defer a reply
  without blocking its executor. The client's transport deadline adds a two-second
  margin to the requested timeout. Configure `ClientOptions::response_margin`
  or Python's `response_margin` in seconds. Cancellation is local. The provider
  keeps its request until completion, reset, shutdown or timeout.
- Blocking methods need an executor thread free to process responses. Avoid
  blocking inside a single-threaded executor or the client's mutually exclusive
  callback group. For blocking calls from callbacks use a multithreaded executor
  and a separate group. C++ accepts `ClientOptions::callback_group`. Python
  creates a separate group by default.
- Failed lookups raise TF2 exceptions. Availability checks return false on
  transform failures. Use an error string in C++ or `return_debug_tuple=True`
  in Python for details. Keep the node alive until the client is destroyed or closed.

Change the provider's [startup parameters](../shm_tf_ros/config/lookup_provider.yaml)
using `ros2 launch shm_tf_ros lookup_provider.launch.py params_file:=/path/to/config.yaml`.
The default limits are 128 pending waits and five seconds per request. A full
queue still serves ready lookups. Excess waits receive `BUSY` and oversized
timeouts receive `INVALID_ARGUMENT`.

## Benchmark

One ROS node making 50 latest lookups/s for 10 seconds on the same host as
the provider. The chain had six dynamic links at 100 Hz and two static links.
Each mode used a separate process with a spinning executor. The empty node
woke at the same rate. All 500 queries per lookup mode completed without errors
or missed slots. The measurements below are from one run on an Intel Core
i5-12500H with ROS 2 Jazzy and Cyclone DDS.

| Client         |   Median |      p99 | Client CPU | Client PSS | Total PSS |
| -------------- | -------: | -------: | ---------: | ---------: | --------: |
| C++ empty      |        — |        — |      0.19% |    6.4 MiB |  25.3 MiB |
| C++ direct     |    26 µs |    46 µs |      0.31% |    8.4 MiB |  26.2 MiB |
| C++ service    |   813 µs | 1,292 µs |      2.12% |    6.6 MiB |  31.3 MiB |
| Python empty   |        — |        — |      0.36% |   41.4 MiB |  61.1 MiB |
| Python direct  |   239 µs |   459 µs |      1.53% |   48.8 MiB |  68.3 MiB |
| Python service | 1,593 µs | 2,223 µs |      6.58% |   45.9 MiB |  71.4 MiB |

CPU is a percentage of one core. PSS apportions shared pages across processes.
Total PSS includes the publisher, listener, client and any provider. The provider
used 8.3–8.5 MiB PSS. Each service client used slightly less memory in this run,
but total memory increased for a single client. Remote lookups also incur
network latency.

Run the comparison on the Linux host from the full workspace.

```bash
ros2 run shm_tf_benchmarks lookup_bench.py --language cpp --hz 50 --seconds 10
ros2 run shm_tf_benchmarks lookup_bench.py --language python --hz 50 --seconds 10
```

Use `--readers 4` for multiple clients, `--workload full` for two historical
timestamps, or `--workload waiting` for a transform requested 5 ms ahead with a
500 ms timeout. The latter includes the time until a new sample arrives.
For multiple clients the runner reports mean client CPU and PSS and the slowest
client percentile for each latency column.
