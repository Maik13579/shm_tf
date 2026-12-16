# Standalone C++

Use the native C++ library to read and write transforms on Linux. The owner can
be a simulator, the standalone server or your own C++ application.
Each shared-memory namespace has one graph owner and can have many readers.
The owner may delegate appends to individual rings.

[Install the library](install.md#c-core) first.

## Link a C++ program

Create a directory for the example and save this as `CMakeLists.txt`. Save
`writer.cpp` and `reader.cpp` from the next two sections in the same directory.

```cmake
cmake_minimum_required(VERSION 3.16)
project(example LANGUAGES CXX)

find_package(shm_tf_core CONFIG REQUIRED)
add_executable(writer writer.cpp)
add_executable(reader reader.cpp)
target_link_libraries(writer PRIVATE shm_tf_core::shm_tf_core)
target_link_libraries(reader PRIVATE shm_tf_core::shm_tf_core)
```

## Write transforms

Save this as `writer.cpp`. It publishes a moving sensor for 30 seconds. A
pose maps coordinates from the child frame into its parent. The timestamps
are integer nanoseconds in this example's monotonic clock.

```cpp
#include <chrono>
#include <thread>

#include <shm_tf_core/graph.hpp>

int main()
{
  shm_tf::WriterOptions options;
  options.domain_id = 0;
  options.shm_namespace = "standalone_demo";
  shm_tf::GraphWriter writer(options);

  for (int i = 0; i < 300; ++i) {
    shm_tf::Pose pose;
    pose.translation.x() = i * 0.01;
    if (writer.insert("map", "sensor", shm_tf::monotonic_now_ns(), pose).status !=
      shm_tf::InsertStatus::accepted)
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

#include <shm_tf_core/buffer.hpp>

int main()
{
  shm_tf::BufferOptions options;
  options.domain_id = 0;
  options.shm_namespace = "standalone_demo";
  shm_tf::Buffer buffer(options);

  const auto result = buffer.lookupTransform("map", "sensor", 0, std::chrono::seconds(1));
  if (!result) {
    std::cerr << shm_tf::describe(result.status) << '\n';
    return 1;
  }
  std::cout << result.pose.translation.transpose() << '\n';
}
```

The reader and graph owner must share the same
domain, namespace, and shared-memory prefix. Publishers and clients using
explicit timestamps need to agree on their time source.
[C++ API](../../shm_tf_core/README.md)

## Build and run the example

From the example directory, point CMake at the native install prefix. The
build produces separate `writer` and `reader` executables.

```bash
cmake -S . -B build -DCMAKE_PREFIX_PATH=/path/to/shm_tf/build/standalone/install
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
#include <shm_tf_core/direct_ring_writer.hpp>

int main()
{
  shm_tf::NamespaceOptions space;
  space.domain_id = 0;
  space.shm_namespace = "standalone_demo";
  shm_tf::DirectRingWriter writer(space, "map", "sensor");
  shm_tf::Pose pose;
  pose.translation.x() = 1.5;
  return writer.insert(shm_tf::monotonic_now_ns(), pose) ==
    shm_tf::InsertStatus::accepted ? 0 : 1;
}
```

Opening a claimed ring or one undergoing a reset can report `EBUSY`. An
append can return `busy` during a reset. If the owner restarts, open a fresh
handle after its replacement comes online.
