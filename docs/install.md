# Build and install

## ROS 2

Put the repository under `src/` in a ROS 2 workspace. Start in the workspace
root with your ROS distribution sourced, for example
`source /opt/ros/jazzy/setup.bash`. Choose one of the following builds.

### Minimal ROS installation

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

### Full ROS installation

Use this for the [adapted packages](../adapted/README.md), bridge, viewers,
benchmarks, experimental preload libraries and [two-PC example](examples/README.md).
The following commands build everything in the workspace.

```bash
rosdep install --from-paths src -riy
colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Source `install/setup.bash` in each terminal, then [try a lookup](getting-started.md).

## Standalone installation without ROS

Start with the C++ core below. You can also install the [C library](#c-library),
[Python bindings](#native-python) or [TCP relay](../tf2_shm_relay/README.md#build-without-ros).

## C++ core

Build the C++ core once for native use. Then follow the C or Python section
if you need either of those interfaces.

From the repository root, build with CMake 3.16 or later, a C++17 toolchain,
and Eigen 3.3 or later.

```bash
prefix="$PWD/build/standalone/install"
cmake -S tf2_shm_core -B build/standalone/core \
  -DTF2_SHM_STANDALONE=ON -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$prefix" -DCMAKE_INSTALL_LIBDIR=lib
cmake --build build/standalone/core --parallel
cmake --install build/standalone/core
```

`TF2_SHM_STANDALONE=ON` selects plain CMake even in a sourced ROS environment.

## Optional static model loaders

Follow the [standalone model build](model-loaders.md#build-without-ros)
after installing the core. For C or Python, also pass `-DTF2_SHM_WITH_MODEL=ON`
to the corresponding CMake command below.

## C library

[Install the C++ core](#c-core) first. From the
repository root, install the C library into the same local prefix.

```bash
prefix="$PWD/build/standalone/install"
cmake -S tf2_shm_c -B build/standalone/c \
  -DTF2_SHM_STANDALONE=ON -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$prefix" -DCMAKE_INSTALL_PREFIX="$prefix" \
  -DCMAKE_INSTALL_LIBDIR=lib
cmake --build build/standalone/c --parallel
cmake --install build/standalone/c
```

The library uses the C++ runtime. A program that links against the installed
library can use a C compiler and the public C header.

## Native Python

[Install the C++ core](#c-core) first. Use
Python 3.10 or later, its development headers, pybind11, and NumPy for
pose and array results.

From the repository root, install the bindings into the same local prefix.

```bash
prefix="$PWD/build/standalone/install"
cmake -S tf2_shm_py -B build/standalone/python \
  -DTF2_SHM_STANDALONE=ON -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$prefix" -DCMAKE_INSTALL_PREFIX="$prefix" \
  -DPython3_EXECUTABLE="$(command -v python3)" -DPYTHON_INSTALL_DIR=python
cmake --build build/standalone/python --parallel
cmake --install build/standalone/python

export PYTHONPATH="$prefix/python${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

Use the same Python interpreter to build the bindings and import them.
