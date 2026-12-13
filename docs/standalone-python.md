# Standalone Python

The native `tf2_shm` module reads and writes shared-memory transforms on Linux.
Use it to share transforms between Python and C++ processes or to read from a
local ROS listener.

## Install the bindings

[Install the C++ core](standalone-cpp.md#install-the-library) first. Use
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

## Publish transforms

Save this as `writer.py`. It publishes for 30 seconds so you can connect a
reader from another terminal.

```python
from time import monotonic_ns, sleep

from tf2_shm import GraphWriter, InsertStatus

with GraphWriter(domain_id=0, shm_namespace="standalone_demo") as writer:
    for i in range(300):
        result = writer.insert(
            "map", "sensor", monotonic_ns(),
            translation=(i * 0.01, 0.0, 0.0),
            quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
        )
        if result.status != InsertStatus.ACCEPTED:
            raise RuntimeError(result.status)
        writer.heartbeat()
        sleep(0.1)
```

A writer owns one namespace at a time. Exiting the context releases it and
wakes waiting readers. Call `heartbeat()` before the lease expires, including
when input is idle. Set `is_static=True` when publishing a fixed transform.
Call `reset()` after a backward clock jump to clear dynamic history and
preserve static transforms.

## Write one configured edge

Start the namespace owner with `GraphWriter(..., direct_writers={"sensor": "map"})`
and keep its heartbeat running. In another process, attach a writer to that
edge and append poses with the same timestamp source as the rest of the graph.

```python
from time import monotonic_ns

from tf2_shm import DirectRingWriter, InsertStatus

with DirectRingWriter("map", "sensor", domain_id=0, shm_namespace="standalone_demo") as writer:
    status = writer.insert(monotonic_ns(), (1.5, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    if status != InsertStatus.ACCEPTED:
        raise RuntimeError(status)
```

Closing the producer releases the claim and leaves its history available.
Reopen the handle when the namespace owner restarts.

## Read from another process

In the reader terminal, set the same two environment variables from the
installation section. Use time zero to read the latest pose.

```python
from tf2_shm import Buffer

with Buffer(domain_id=0, shm_namespace="standalone_demo") as buffer:
    timestamp, position, quaternion_xyzw = buffer.lookup_pose(
        "map", "sensor", timestamp_ns=0, timeout=1.0, return_timestamp=True,
    )
    print(timestamp, position, quaternion_xyzw)
```

The C++ and Python examples use the same namespace and frame names. You can
run the C++ writer with the Python reader or the Python writer with the C++
reader. [Native Python API](../tf2_shm_py/README.md)
