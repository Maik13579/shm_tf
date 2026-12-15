# Standalone C

A C program can read and write shared-memory transforms on Linux. The C
library uses the same history and lookup code as the C++ and Python clients.

[Install the library](install.md#c-library) first.

## Publish from C

Save this as `writer.c` at the repository root. It stores a static transform
from `map` to `sensor` and keeps the writer alive for 30 seconds. The sensor
is 1.5 metres along the map frame’s X axis.

```c
#include <stdio.h>
#include <unistd.h>

#include <tf2_shm_c/tf2_shm.h>

int main(void)
{
    const tf2_shm_writer_options options = {
        .namespace_options = {
            .shm_namespace = "standalone_demo",
            .domain_id = 0,
            .use_domain_id = 1,
        },
    };
    const tf2_shm_pose mount = {1, {1.5, 0.0, 0.0}, {0.0, 0.0, 0.0, 1.0}};
    tf2_shm_writer *writer = NULL;
    tf2_shm_status status = tf2_shm_writer_open(&options, &writer);
    if (status == TF2_SHM_OK) {
        status = tf2_shm_writer_insert(writer, "map", "sensor", &mount, 1);
        for (int i = 0; i < 30 && status == TF2_SHM_OK; ++i) {
            status = tf2_shm_writer_heartbeat(writer);
            sleep(1);
        }
        tf2_shm_writer_destroy(writer);
    }
    if (status != TF2_SHM_OK) {
        fprintf(stderr, "%s\n", tf2_shm_status_string(status));
        return 1;
    }
    return 0;
}
```

## Build and run the writer and reader

Build the writer and the supplied [C reader](../../tf2_shm_c/examples/read_pose.c)
from the repository root. The C library uses the C++ runtime. A C compiler can
link against its public C interface.

```bash
prefix="$PWD/build/standalone/install"
cc -std=c99 -I"$prefix/include" writer.c -L"$prefix/lib" -Wl,-rpath-link,"$prefix/lib" -ltf2_shm_c \
  -o build/standalone/write_pose
cmake -S tf2_shm_c/examples -B build/standalone/c-example -DCMAKE_PREFIX_PATH="$prefix"
cmake --build build/standalone/c-example
```

Set the library path in both terminals. In the first, run the writer.

```bash
export LD_LIBRARY_PATH="$PWD/build/standalone/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
./build/standalone/write_pose
```

In the second, run `./build/standalone/c-example/read_pose`. It prints
`1.500000 0.000000 0.000000`. Both use domain 0 and the `standalone_demo`
namespace. You can also use the supplied [Python writer](../../tf2_shm_c/examples/write_pose.py)
with this reader.

Call `tf2_shm_writer_heartbeat()` before the writer’s lease expires, including
when input is idle. Call `tf2_shm_writer_reset()` after a backward clock jump.
[C API](../../tf2_shm_c/README.md)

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
