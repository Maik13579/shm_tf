# Build and install

## ROS 2

Place the checkout under `src/` in your ROS 2 workspace. From the workspace
root, build the listener, both ROS wrappers, and the CLI.

```bash
source /opt/ros/jazzy/setup.bash  # Use your installed ROS 2 distro.
rosdep install --from-paths src -riy
colcon build --base-paths src --packages-up-to tf2_shm_ros tf2_shm_ros_py tf2_shm_cli \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Source `install/setup.bash` in each terminal you use for the ROS examples.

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
