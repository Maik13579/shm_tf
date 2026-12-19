# shm_tf

[![ROS 2 Humble](https://github.com/Maik13579/shm_tf/actions/workflows/ros2-humble.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/shm_tf/actions/workflows/ros2-humble.yml?query=branch%3Amain+event%3Apush)
[![ROS 2 Jazzy](https://github.com/Maik13579/shm_tf/actions/workflows/ros2-jazzy.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/shm_tf/actions/workflows/ros2-jazzy.yml?query=branch%3Amain+event%3Apush)
[![ROS 2 Lyrical](https://github.com/Maik13579/shm_tf/actions/workflows/ros2-lyrical.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/shm_tf/actions/workflows/ros2-lyrical.yml?query=branch%3Amain+event%3Apush)
[![ROS 2 Rolling](https://github.com/Maik13579/shm_tf/actions/workflows/ros2-rolling.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/shm_tf/actions/workflows/ros2-rolling.yml?query=branch%3Amain+event%3Apush)

[![Native C](https://github.com/Maik13579/shm_tf/actions/workflows/native-c.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/shm_tf/actions/workflows/native-c.yml?query=branch%3Amain+event%3Apush)
[![Native C++](https://github.com/Maik13579/shm_tf/actions/workflows/native-cpp.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/shm_tf/actions/workflows/native-cpp.yml?query=branch%3Amain+event%3Apush)
[![Native Python](https://github.com/Maik13579/shm_tf/actions/workflows/native-python.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/shm_tf/actions/workflows/native-python.yml?query=branch%3Amain+event%3Apush)
[![Native Rust](https://github.com/Maik13579/shm_tf/actions/workflows/native-rust.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/shm_tf/actions/workflows/native-rust.yml?query=branch%3Amain+event%3Apush)

`shm_tf` lets C, C++, Python, and Rust applications on the same Linux machine share
one history of coordinate transforms. Applications can look up the latest
transform or go back to a specific time, for example to place a lidar point
on a map using the robot’s pose when the scan was taken.

In ROS 2, one listener collects `/tf` and `/tf_static`. C++ and Python nodes
use [TF2](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Tf2.html)-compatible
lookup APIs to read directly from shared memory without maintaining a separate
copy of the transform history. The native C, C++, Python, and Rust APIs also work
without ROS.

[![The map frame leads to odom and base_link, each with a dynamic ring buffer. The lidar and camera mounts share a static page.](docs/images/frame-histories.svg)](docs/architecture.md#follow-a-lookup)

**[Get started without ROS](docs/native/README.md)** · **[Get started with ROS 2](docs/ros/README.md)**

[Choose a setup](docs/overview.md#which-setup-fits-my-robot) · [API reference](docs/api/README.md) · [Architecture](docs/architecture.md) · [Tracing](docs/tracing.md) · [Benchmarks](shm_tf_benchmarks/README.md)

[Direct writers](docs/direct-writers.md) · [Transform writers](docs/transform-writers.md) · [One robot, multiple PCs](docs/distributed.md) · [Two-PC example](docs/examples/README.md)

With 32 C++ clients on one ROS 2 Jazzy host, `shm_tf` and standard TF2 each served 3,200 latest lookups/s. Total memory was **89.4 MiB PSS** for `shm_tf` and **224.7 MiB PSS** for standard TF2. CPU use was **0.174** and **0.773 cores**, respectively. [Benchmark setup and results](shm_tf_benchmarks/README.md)

## Packages

### Native packages

These packages work without ROS.

| Package | What it provides |
| --- | --- |
| [shm_tf_core](shm_tf_core/README.md) | Native C++ reader, writer, and transform math. |
| [shm_tf_c](shm_tf_c/README.md) | Native C reader and writer. |
| [shm_tf_rust](shm_tf_rust/README.md) | Safe Rust readers and writers backed by the C library. |
| [shm_tf_py](shm_tf_py/README.md) | Native Python reader and writer, with NumPy outputs for lookups. |
| [shm_tf_server](shm_tf_server/README.md) | Run a standalone graph owner with a YAML configuration, model files and native writers. |
| [shm_tf_model](docs/model-loaders.md) | Load fixed transforms from URDF, YAML and JSON files or define them in code. |
| [shm_tf_relay](shm_tf_relay/README.md) | Native TCP relay for fixed edges and dynamically discovered children between PCs on one robot. |

### ROS 2 packages

| Package | What it provides |
| --- | --- |
| [shm_tf_ros](shm_tf_ros/README.md) | ROS 2 listener, diagnostics, and TF2 C++ compatibility. |
| [shm_tf_ros_py](shm_tf_ros_py/README.md) | ROS 2 message, time, and async compatibility for Python. |
| [shm_tf_bridge](shm_tf_bridge/README.md) | ROS 2 components and a C++ writer for odometry, poses and transforms. |
| [shm_tf_client](shm_tf_client/README.md) | C++ and Python service clients for nodes without shared-memory access. |
| [shm_tf_interfaces](shm_tf_interfaces/README.md) | ROS 2 service definitions for the read-only lookup provider. |

### Tools and visualization

| Package | What it provides |
| --- | --- |
| [shm_tf_cli](shm_tf_cli/README.md) | `ros2 shm_tf` commands for inspecting frames and looking up transforms. |
| [shm_tf_rviz](shm_tf_rviz/README.md) | Shared-memory frame transformer and compatible displays for RViz. |
| [shm_tf_rqt](shm_tf_rqt/README.md) | rqt viewer for the shared-memory TF tree and frame histories. |
| [shm_tf_benchmarks](shm_tf_benchmarks/README.md) | Comparisons with standard TF2 and the TF2 action server. |
| [shm_tf_preload](shm_tf_preload/README.md) | Experimental runtime adapters for C++ and Python TF2 readers and C++ broadcasters. |

### [Adapted ROS 2 packages](adapted/README.md)

| Package | What it provides |
| --- | --- |
| [shm_tf_controllers](adapted/shm_tf_controllers/README.md) | ros2_control plugins that write mobile base transforms during controller updates. |
| [shm_tf_gz_bridge](adapted/shm_tf_gz_bridge/README.md) | Gazebo Transport pose arrays written directly to dynamic TF rings with optional ROS publication. |
| [shm_tf_robot_localization](adapted/shm_tf_robot_localization/README.md) | EKF and UKF components and executables with shared-memory TF reads and writes. |
| [shm_tf_robot_state_publisher](adapted/shm_tf_robot_state_publisher/README.md) | Joint transforms written directly to shared memory and a URDF-to-YAML generator. |

## Compatibility

- ROS 2 CI covers Humble, Jazzy, Lyrical, and Rolling on x86-64, plus Jazzy on ARM64. Targets Linux on x86-64 and ARM64. The listener and compatibility wrappers use ROS 2. Native C, C++, Python, and Rust clients can read and write transforms without ROS. [CI workflows](.github/workflows)
- The C++ wrapper implements TF2’s buffer interfaces and supports `tf2_ros::MessageFilter`. The Python ROS wrapper supports TF2 lookup, transform, and async methods. For libraries that take a concrete `tf2_ros::Buffer`, use the [read-only C++ adapter](docs/api/ros-cpp.md#compatiblebuffer).

[Apache License 2.0](LICENSE)
