# Getting started

Choose the process that will own the transform history on this host.
Run one owner per shared-memory namespace. Native and ROS clients can read
the same history.

| | Native Linux | ROS 2 |
| --- | --- | --- |
| First lookup | [Share a sensor mount between processes](native/README.md) | [Read a transform published on TF](ros/README.md) |
| Install | [CMake](native/install.md) | [colcon](ros/install.md) |
| Examples | [C](native/c.md) · [C++](native/cpp.md) · [Python](native/python.md) | [C++](ros/cpp.md) · [Python](ros/python.md) |
| Graph owner | [Standalone server](../tf2_shm_server/README.md) or an embedded `GraphWriter` | [Listener](ros/listener-configuration.md) |
| Multiple PCs | [Native relay](../tf2_shm_relay/README.md) | [Distributed launch](distributed.md) |

## If the first lookup fails

- Check that the owner is running and both processes can see the same
  `/dev/shm`. Match their domain ID, shared-memory prefix and namespace.
- Check frame names and direction. A lookup from `lidar` into `base`
  takes `base` first and `lidar` second.
- Try the latest transform first. For a historical lookup, all dynamic
  edges in the path need data covering the requested time.

[Overview](overview.md) · [API reference](api/README.md) · [How lookups work](architecture.md)
