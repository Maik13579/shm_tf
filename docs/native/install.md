# Install the native libraries and tools

Start with the C++ core below. You can also install the [C library](#c-library),
[Python bindings](#native-python), [Rust crate](#native-rust), [native graph server](../../tf2_shm_server/README.md#build-without-ros)
or [TCP relay](../../tf2_shm_relay/README.md#build-without-ros).

## C++ core

Build the C++ core once for native use. For Rust, install the C library next.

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

Follow the [standalone model build](../model-loaders.md#build-without-ros)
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

## Native Rust

[Install the C library](#c-library) from this checkout first. Use stable Rust
with Cargo, Clang and libclang development headers. Cargo generates the
bindings from the installed headers. Run from the repository root.

```bash
export TF2_SHM_PREFIX="$PWD/build/standalone/install"
export LD_LIBRARY_PATH="$TF2_SHM_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cargo run --manifest-path tf2_shm_rust/Cargo.toml --locked --example lookup
```

[Use Rust in your application](rust.md) or [browse the Rust API](../api/rust.md).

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

[Try your first lookup](README.md)
