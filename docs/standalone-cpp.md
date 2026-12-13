# Standalone C++

Use the native C++ library to read and write transforms on Linux. A writer can
be a ROS listener, a simulator, or any C++ program with timestamped poses.
Each shared-memory namespace has one graph owner and can have many readers.
The owner may delegate appends to individual rings.

[Install the library](install.md#c-core) first.

## Link a C++ program

Create a directory for the example and save this as `CMakeLists.txt`. Save
`writer.cpp` and `reader.cpp` from the next two sections in the same directory.

```cmake
cmake_minimum_required(VERSION 3.16)
project(example LANGUAGES CXX)

find_package(tf2_shm_core CONFIG REQUIRED)
add_executable(writer writer.cpp)
add_executable(reader reader.cpp)
target_link_libraries(writer PRIVATE tf2_shm_core::tf2_shm_core)
target_link_libraries(reader PRIVATE tf2_shm_core::tf2_shm_core)
```

## Write transforms

Save this as `writer.cpp`. It publishes a moving sensor for 30 seconds. A
pose maps coordinates from the child frame into its parent. The timestamps
are integer nanoseconds in this example's monotonic clock.

```cpp
#include <chrono>
#include <thread>

#include <tf2_shm_core/graph.hpp>

int main()
{
  tf2_shm::WriterOptions options;
  options.domain_id = 0;
  options.shm_namespace = "standalone_demo";
  tf2_shm::GraphWriter writer(options);

  for (int i = 0; i < 300; ++i) {
    tf2_shm::Pose pose;
    pose.translation.x() = i * 0.01;
    if (writer.insert("map", "sensor", tf2_shm::monotonic_now_ns(), pose).status !=
      tf2_shm::InsertStatus::accepted)
    {
      return 1;
    }
    writer.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}
```

A long-running writer must call `heartbeat()` before its lease expires,
including during gaps in input. The default lease is 3 seconds. Call
`reset()` if your timestamp source jumps backward to clear dynamic history
and preserve static transforms.

## Read from another process

Save this as `reader.cpp`. The reader uses the same domain and namespace.
Time zero requests the latest transform. Run the reader while the writer is
running. It can also wait up to one second for the writer to start.

```cpp
#include <chrono>
#include <iostream>

#include <tf2_shm_core/buffer.hpp>

int main()
{
  tf2_shm::BufferOptions options;
  options.domain_id = 0;
  options.shm_namespace = "standalone_demo";
  tf2_shm::Buffer buffer(options);

  const auto result = buffer.lookupTransform("map", "sensor", 0, std::chrono::seconds(1));
  if (!result) {
    std::cerr << tf2_shm::describe(result.status) << '\n';
    return 1;
  }
  std::cout << result.pose.translation.transpose() << '\n';
}
```

The same reader can read from a ROS listener on the host. Match the listener's
domain, namespace, and shared-memory prefix. Publishers and clients using
explicit timestamps need to agree on their time source.
[C++ API](../tf2_shm_core/README.md)

## Build and run the example

From the example directory, point CMake at the native install prefix. The
build produces separate `writer` and `reader` executables.

```bash
cmake -S . -B build -DCMAKE_PREFIX_PATH=/path/to/tf2_shm/build/standalone/install
cmake --build build
```

Start `./build/writer` in one terminal, then run `./build/reader` from another
before the writer exits. The output shows the latest translation along the X
axis followed by two zeroes.

## Write one configured edge

In the owner process, set `options.direct_writers = {{"sensor", "map"}};`
before constructing the `GraphWriter`. Keep the owner running and renew its
heartbeat. From the producer process, open the matching edge once before
publishing.

```cpp
#include <tf2_shm_core/direct_ring_writer.hpp>

int main()
{
  tf2_shm::NamespaceOptions space;
  space.domain_id = 0;
  space.shm_namespace = "standalone_demo";
  tf2_shm::DirectRingWriter writer(space, "map", "sensor");
  tf2_shm::Pose pose;
  pose.translation.x() = 1.5;
  return writer.insert(tf2_shm::monotonic_now_ns(), pose) ==
    tf2_shm::InsertStatus::accepted ? 0 : 1;
}
```

Opening a claimed ring or one undergoing a reset can report `EBUSY`. An
append can return `busy` during a reset. If the owner restarts, open a fresh
handle after its replacement comes online.
