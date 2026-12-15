# Install the ROS 2 packages

Put the repository under `src/` in a ROS 2 workspace. Start in the workspace
root with your ROS distribution sourced, for example
`source /opt/ros/jazzy/setup.bash`. Choose one of the following builds.

## Minimal ROS installation

For the listener, ROS C++ and Python buffers, and CLI, use these Bash commands.
Selecting the dependency paths before running rosdep keeps Gazebo, RViz and
controller dependencies out of this installation.

```bash
packages=(tf2_shm_ros tf2_shm_ros_py tf2_shm_cli)
mapfile -t paths < <(colcon list --base-paths src --packages-up-to "${packages[@]}" --paths-only)
rosdep install --from-paths "${paths[@]}" -riy
colcon build --base-paths src --packages-up-to "${packages[@]}" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

This includes the lookup provider and native relay. For a service-only client
on another PC, use `packages=(tf2_shm_client)` instead. To add a specific adapter,
append its package name to the array before running the commands.

## Full ROS installation

Use this for the [adapted packages](../../adapted/README.md), bridge, viewers,
benchmarks, experimental preload libraries and [two-PC example](../examples/README.md).
The following commands build everything in the workspace.

```bash
rosdep install --from-paths src -riy
colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Source `install/setup.bash` in each terminal, then [try a lookup](README.md).
