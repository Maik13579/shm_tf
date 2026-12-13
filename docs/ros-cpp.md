# Getting started with ROS 2 and C++

[Install the ROS packages](install.md#ros-2) and [start the demo listener and
publisher](getting-started.md#start-a-ros-2-listener). Use
`tf2_shm_ros::Buffer` to look up a `geometry_msgs::msg::TransformStamped`.

## Look up a transform

Save this as `lookup.cpp`.

```cpp
#include <iostream>

#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_shm_ros/buffer.hpp>

int main()
{
  tf2_shm_ros::Buffer buffer;
  try {
    const auto tf = buffer.lookupTransform(
      "map", "lidar", tf2::TimePointZero, tf2::durationFromSec(2.0));
    const auto & t = tf.transform.translation;
    std::cout << t.x << ' ' << t.y << ' ' << t.z << '\n';
  } catch (const tf2::TransformException & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
```

Put this `CMakeLists.txt` next to it. In an existing ROS package, use the same
exported target and declare `tf2_shm_ros` in `package.xml`.

```cmake
cmake_minimum_required(VERSION 3.16)
project(tf_lookup LANGUAGES CXX)

find_package(tf2_shm_ros REQUIRED)
add_executable(tf_lookup lookup.cpp)
target_link_libraries(tf_lookup PRIVATE tf2_shm_ros::tf2_shm_ros)
```

In the terminal where you sourced the workspace, build and run the example.

```bash
cmake -S . -B build
cmake --build build
./build/tf_lookup
```

The demo prints `1 0 0`. `tf2::TimePointZero` requests the latest transform.
The two-second timeout lets the lookup wait for the data to arrive. For a
sensor message, use the message’s timestamp to look up the pose at capture time.
The synchronous example reads shared memory without creating a ROS node.

## Wait without blocking a ROS callback

In a ROS node, construct the buffer with `tf2_shm_ros::Buffer buffer(*node)`
and keep it alive as long as it is in use. Call `waitForTransform()` with a
completion callback, then keep spinning the executor. A ready transform can
complete inline. Deferred callbacks run on the node’s executor.
[Async API and MessageFilter example](../tf2_shm_ros/README.md#use-a-messagefilter)
