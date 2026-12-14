# tf2_shm

[![ROS 2 Humble](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-humble.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-humble.yml?query=branch%3Amain+event%3Apush)
[![ROS 2 Jazzy](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-jazzy.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-jazzy.yml?query=branch%3Amain+event%3Apush)
[![ROS 2 Lyrical](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-lyrical.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-lyrical.yml?query=branch%3Amain+event%3Apush)
[![ROS 2 Rolling](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-rolling.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/ros2-rolling.yml?query=branch%3Amain+event%3Apush)

[![Native C](https://github.com/Maik13579/tf2_shm/actions/workflows/native-c.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/native-c.yml?query=branch%3Amain+event%3Apush)
[![Native C++](https://github.com/Maik13579/tf2_shm/actions/workflows/native-cpp.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/native-cpp.yml?query=branch%3Amain+event%3Apush)
[![Native Python](https://github.com/Maik13579/tf2_shm/actions/workflows/native-python.yml/badge.svg?branch=main&event=push)](https://github.com/Maik13579/tf2_shm/actions/workflows/native-python.yml?query=branch%3Amain+event%3Apush)

[TF2](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Tf2.html) is
the ROS 2 library that tracks how coordinate frames relate over time.
If a lidar detects a point, TF2 lets you express that point in map coordinates
using the robot’s pose when the scan was taken.

`tf2_shm` lets applications on the same Linux host share a transform history.
One ROS 2 listener collects `/tf` and `/tf_static`, and clients look up the
latest or historical transforms directly in shared memory. C, C++, and Python
programs can also write and read transforms without ROS.

[Overview](docs/overview.md) · [Build and install](docs/install.md) · [Getting started](docs/getting-started.md) · [Direct writers](docs/direct-writers.md)

[API reference](docs/api/README.md) · [Architecture](docs/architecture.md) · [Tracing](docs/tracing.md) · [Benchmarks](tf2_shm_benchmarks/README.md)

## Packages

| Package                                            | What it provides                                                         |
| -------------------------------------------------- | ------------------------------------------------------------------------ |
| [tf2_shm_core](tf2_shm_core/README.md)             | Native C++ reader, writer, and transform math.                           |
| [tf2_shm_c](tf2_shm_c/README.md)                   | Native C reader and writer.                                              |
| [tf2_shm_ros](tf2_shm_ros/README.md)               | ROS 2 listener, diagnostics, and TF2 C++ compatibility.                  |
| [tf2_shm_bridge](tf2_shm_bridge/README.md)         | ROS 2 components and a C++ writer for odometry, poses and transforms.   |
| [tf2_shm_py](tf2_shm_py/README.md)                 | Native Python reader and writer, with NumPy outputs for lookups.         |
| [tf2_shm_ros_py](tf2_shm_ros_py/README.md)         | ROS 2 message, time, and async compatibility for Python.                 |
| [tf2_shm_cli](tf2_shm_cli/README.md)               | `ros2 tf2_shm` commands for inspecting frames and looking up transforms. |
| [tf2_shm_rviz](tf2_shm_rviz/README.md)             | Shared-memory frame transformer and compatible displays for RViz.         |
| [tf2_shm_rqt](tf2_shm_rqt/README.md)               | rqt viewer for the shared-memory TF tree and frame histories.            |
| [tf2_shm_preload](tf2_shm_preload/README.md)       | Experimental runtime adapters for C++ and Python TF2 readers and C++ broadcasters. |
| [tf2_shm_benchmarks](tf2_shm_benchmarks/README.md) | Comparisons with standard TF2 and the TF2 action server.                 |

### [Adapted ROS 2 packages](adapted/README.md)

| Package | What it provides |
| --- | --- |
| [tf2_shm_controllers](adapted/tf2_shm_controllers/README.md) | ros2_control plugins that write mobile base transforms during controller updates. |
| [tf2_shm_gz_bridge](adapted/tf2_shm_gz_bridge/README.md) | Gazebo Transport pose arrays written directly to dynamic TF rings with optional ROS publication. |
| [tf2_shm_robot_localization](adapted/tf2_shm_robot_localization/README.md) | EKF and UKF components and executables with shared-memory TF reads and writes. |
| [tf2_shm_robot_state_publisher](adapted/tf2_shm_robot_state_publisher/README.md) | Joint transforms written directly to shared memory and a URDF-to-YAML generator. |

## Compatibility

- ROS 2 CI covers Humble, Jazzy, Lyrical, and Rolling on x86-64, plus Jazzy on ARM64. Targets Linux on x86-64 and ARM64. The listener and compatibility wrappers use ROS 2. Native C, C++, and Python clients can read and write transforms without ROS. [CI workflows](.github/workflows)
- The C++ wrapper implements TF2’s buffer interfaces and supports `tf2_ros::MessageFilter`. The Python ROS wrapper supports TF2 lookup, transform, and async methods. Code that writes transforms or requires a concrete `tf2_ros::Buffer` needs an adapter.

[Apache License 2.0](LICENSE)
