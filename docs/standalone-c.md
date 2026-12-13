# Standalone C

A C program can read and write shared-memory transforms on Linux. The C
library uses the same history and lookup code as the C++ and Python clients.

## Install the C library

[Install the C++ core](standalone-cpp.md#install-the-library) first. From the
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

## Read a transform from a Python writer

[Install the native Python bindings](standalone-python.md#install-the-bindings)
and set their environment variables in the writer terminal. Start the
[Python example](../tf2_shm_c/examples/write_pose.py), which holds a static
`map` to `sensor` transform until you stop it.

```bash
python3 tf2_shm_c/examples/write_pose.py
```

In another terminal, build and run the [C reader](../tf2_shm_c/examples/read_pose.c).
It links against the installed `tf2_shm_c::tf2_shm_c` CMake target.

```bash
cmake -S tf2_shm_c/examples -B build/standalone/c-example \
  -DCMAKE_PREFIX_PATH="$PWD/build/standalone/install"
cmake --build build/standalone/c-example
build/standalone/c-example/read_pose
```

The reader prints the translation `1.500000 0.000000 0.000000`. The two
examples use domain 0 and the `standalone_demo` namespace. The reader can
also wait up to two seconds if it starts first.

## Publish from C

Open the graph writer in the namespace your clients use. Each namespace has
one graph writer and can delegate individual rings. Pass the child pose
expressed in its parent frame.

```c
tf2_shm_writer_options options = {0};
options.namespace_options.shm_namespace = "standalone_demo";
options.namespace_options.use_domain_id = 1;
tf2_shm_writer *writer = NULL;
tf2_shm_status status = tf2_shm_writer_open(&options, &writer);
if (status == TF2_SHM_OK) {
    const tf2_shm_pose mount = {1, {1.5, 0.0, 0.0}, {0.0, 0.0, 0.0, 1.0}};
    status = tf2_shm_writer_insert(writer, "map", "sensor", &mount, 1);
}
```

While serving readers, call `tf2_shm_writer_heartbeat()` before the lease
expires, including when input is idle. Call `tf2_shm_writer_reset()` after
a backward clock jump and `tf2_shm_writer_destroy()` when shutting down.
Zero-initialized options select the native defaults. Use a matching domain,
prefix, and namespace when reading from an existing ROS listener.
[C API](../tf2_shm_c/README.md)

## Write one configured edge

In the owner process, open the namespace with
`tf2_shm_writer_open_with_direct_edges()`, passing an array of edges such as
`{{.parent = "map", .child = "sensor", .capacity = 64}}`. Keep renewing the
owner's heartbeat. In the producer process, claim the edge before appending.

```c
tf2_shm_namespace_options space = {
    .shm_namespace = "standalone_demo", .use_domain_id = 1,
};
tf2_shm_ring_writer *writer = NULL;
tf2_shm_status status = tf2_shm_ring_writer_open(&space, "map", "sensor", &writer);
if (status == TF2_SHM_OK) {
    const tf2_shm_pose pose = {1, {1.5, 0.0, 0.0}, {0.0, 0.0, 0.0, 1.0}};
    status = tf2_shm_ring_writer_insert(writer, &pose);
    tf2_shm_ring_writer_destroy(writer);
}
```

Use your application's timestamp in nanoseconds in place of `1`. Reopen a
stale handle after a namespace restart.
