# Build and install

| Environment | Build instructions |
| --- | --- |
| Linux applications without ROS | [Install the C++ core](native/install.md#c-core), then add [C](native/install.md#c-library) or [Python](native/install.md#native-python) as needed. |
| Standalone graph owner | [Build the native server](../tf2_shm_server/README.md#build-without-ros) with the core and model library. |
| ROS 2 listener, buffers and CLI | [Minimal workspace](ros/install.md#minimal-ros-installation) |
| ROS 2 adapters, viewers and benchmarks | [Full workspace](ros/install.md#full-ros-installation) |

If a native client and a ROS listener share a machine, the ROS workspace
can provide the native libraries too. Source the same workspace in each
terminal to keep the versions aligned.

[Try a native lookup](native/README.md) · [Try a ROS 2 lookup](ros/README.md)
