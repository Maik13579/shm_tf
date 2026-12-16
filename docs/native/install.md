# Install the native libraries and tools

Start with the C++ core below. You can also install the [C library](#c-library),
[Python bindings](#native-python), [Rust crate](#native-rust), [native graph server](../../shm_tf_server/README.md#build-without-ros)
or [TCP relay](../../shm_tf_relay/README.md#build-without-ros).

## C++ core

Build the C++ core once for native use. For Rust, install the C library next.

From the repository root, build with CMake 3.16 or later, a C++17 toolchain,
and Eigen 3.3 or later.

```bash
prefix="$PWD/build/standalone/install"
cmake -S shm_tf_core -B build/standalone/core \
  -DSHM_TF_STANDALONE=ON -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$prefix" -DCMAKE_INSTALL_LIBDIR=lib
cmake --build build/standalone/core --parallel
cmake --install build/standalone/core
```

`SHM_TF_STANDALONE=ON` selects plain CMake even in a sourced ROS environment.

## Optional static model loaders

Follow the [standalone model build](../model-loaders.md#build-without-ros)
after installing the core. For C or Python, also pass `-DSHM_TF_WITH_MODEL=ON`
to the corresponding CMake command below.

## C library

[Install the C++ core](#c-core) first. From the
repository root, install the C library into the same local prefix.

```bash
prefix="$PWD/build/standalone/install"
cmake -S shm_tf_c -B build/standalone/c \
  -DSHM_TF_STANDALONE=ON -DCMAKE_BUILD_TYPE=Release \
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
export SHM_TF_PREFIX="$PWD/build/standalone/install"
export LD_LIBRARY_PATH="$SHM_TF_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cargo run --manifest-path shm_tf_rust/Cargo.toml --locked --example lookup
```

[Use Rust in your application](rust.md) or [browse the Rust API](../api/rust.md).

## Native Python

[Install the C++ core](#c-core) first. Use
Python 3.10 or later, its development headers, pybind11, and NumPy for
pose and array results.

From the repository root, install the bindings into the same local prefix.

```bash
prefix="$PWD/build/standalone/install"
cmake -S shm_tf_py -B build/standalone/python \
  -DSHM_TF_STANDALONE=ON -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$prefix" -DCMAKE_INSTALL_PREFIX="$prefix" \
  -DPython3_EXECUTABLE="$(command -v python3)" -DPYTHON_INSTALL_DIR=python
cmake --build build/standalone/python --parallel
cmake --install build/standalone/python

export PYTHONPATH="$prefix/python${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

Use the same Python interpreter to build the bindings and import them.

[Try your first lookup](README.md)
