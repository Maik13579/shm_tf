# tf2_shm

[![ROS 2 Humble](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-humble.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-humble.yml?query=branch%3Amain+event%3Apush)
[![ROS 2 Jazzy](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-jazzy.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-jazzy.yml?query=branch%3Amain+event%3Apush)
[![ROS 2 Lyrical](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-lyrical.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-lyrical.yml?query=branch%3Amain+event%3Apush)
[![ROS 2 Rolling](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-rolling.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-rolling.yml?query=branch%3Amain+event%3Apush)

[![Native C](https://github.com/Maik13579/tf2_shm/actions/workflows/native-c.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/native-c.yml?query=branch%3Amain+event%3Apush)
[![Native C++](https://github.com/Maik13579/tf2_shm/actions/workflows/native-cpp.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/native-cpp.yml?query=branch%3Amain+event%3Apush)
[![Native Python](https://github.com/Maik13579/tf2_shm/actions/workflows/native-python.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/native-python.yml?query=branch%3Amain+event%3Apush)
[![Native Rust](https://github.com/Maik13579/tf2_shm/actions/workflows/native-rust.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/native-rust.yml?query=branch%3Amain+event%3Apush)

`tf2_shm` lets C, C++, Python, and Rust applications on the same Linux machine share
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

[Choose a setup](docs/overview.md#which-setup-fits-my-robot) · [API reference](docs/api/README.md) · [Architecture](docs/architecture.md) · [Tracing](docs/tracing.md) · [Benchmarks](tf2_shm_benchmarks/README.md)

[Direct writers](docs/direct-writers.md) · [Transform writers](docs/transform-writers.md) · [One robot, multiple PCs](docs/distributed.md) · [Two-PC example](docs/examples/README.md)

## Packages

### Native packages

These packages work without ROS.

| Package | What it provides |
| --- | --- |
| [tf2_shm_core](tf2_shm_core/README.md) | Native C++ reader, writer, and transform math. |
| [tf2_shm_c](tf2_shm_c/README.md) | Native C reader and writer. |
| [tf2_shm_rust](tf2_shm_rust/README.md) | Safe Rust readers and writers backed by the C library. |
| [tf2_shm_py](tf2_shm_py/README.md) | Native Python reader and writer, with NumPy outputs for lookups. |
| [tf2_shm_server](tf2_shm_server/README.md) | Run a standalone graph owner with a YAML configuration, model files and native writers. |
| [tf2_shm_model](docs/model-loaders.md) | Load fixed transforms from URDF, YAML and JSON files or define them in code. |
| [tf2_shm_relay](tf2_shm_relay/README.md) | Native TCP relay for fixed edges and dynamically discovered children between PCs on one robot. |

### ROS 2 packages

| Package | What it provides |
| --- | --- |
| [tf2_shm_ros](tf2_shm_ros/README.md) | ROS 2 listener, diagnostics, and TF2 C++ compatibility. |
| [tf2_shm_ros_py](tf2_shm_ros_py/README.md) | ROS 2 message, time, and async compatibility for Python. |
| [tf2_shm_bridge](tf2_shm_bridge/README.md) | ROS 2 components and a C++ writer for odometry, poses and transforms. |
| [tf2_shm_client](tf2_shm_client/README.md) | C++ and Python service clients for nodes without shared-memory access. |
| [tf2_shm_interfaces](tf2_shm_interfaces/README.md) | ROS 2 service definitions for the read-only lookup provider. |

### Tools and visualization

| Package | What it provides |
| --- | --- |
| [tf2_shm_cli](tf2_shm_cli/README.md) | `ros2 tf2_shm` commands for inspecting frames and looking up transforms. |
| [tf2_shm_rviz](tf2_shm_rviz/README.md) | Shared-memory frame transformer and compatible displays for RViz. |
| [tf2_shm_rqt](tf2_shm_rqt/README.md) | rqt viewer for the shared-memory TF tree and frame histories. |
| [tf2_shm_benchmarks](tf2_shm_benchmarks/README.md) | Comparisons with standard TF2 and the TF2 action server. |
| [tf2_shm_preload](tf2_shm_preload/README.md) | Experimental runtime adapters for C++ and Python TF2 readers and C++ broadcasters. |

### [Adapted ROS 2 packages](adapted/README.md)

| Package | What it provides |
| --- | --- |
| [tf2_shm_controllers](adapted/tf2_shm_controllers/README.md) | ros2_control plugins that write mobile base transforms during controller updates. |
| [tf2_shm_gz_bridge](adapted/tf2_shm_gz_bridge/README.md) | Gazebo Transport pose arrays written directly to dynamic TF rings with optional ROS publication. |
| [tf2_shm_robot_localization](adapted/tf2_shm_robot_localization/README.md) | EKF and UKF components and executables with shared-memory TF reads and writes. |
| [tf2_shm_robot_state_publisher](adapted/tf2_shm_robot_state_publisher/README.md) | Joint transforms written directly to shared memory and a URDF-to-YAML generator. |

## Compatibility

- ROS 2 CI covers Humble, Jazzy, Lyrical, and Rolling on x86-64, plus Jazzy on ARM64. Targets Linux on x86-64 and ARM64. The listener and compatibility wrappers use ROS 2. Native C, C++, Python, and Rust clients can read and write transforms without ROS. [CI workflows](.github/workflows)
- The C++ wrapper implements TF2’s buffer interfaces and supports `tf2_ros::MessageFilter`. The Python ROS wrapper supports TF2 lookup, transform, and async methods. For libraries that take a concrete `tf2_ros::Buffer`, use the [read-only C++ adapter](docs/api/ros-cpp.md#compatiblebuffer).

[Apache License 2.0](LICENSE)
