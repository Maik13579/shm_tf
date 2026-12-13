# Standalone Python

The native `tf2_shm` module reads and writes shared-memory transforms on Linux.
Use it to share transforms between Python and C++ processes or to read from a
local ROS listener.

[Install the library](install.md#native-python) first.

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

## Read from another process

Save this as `reader.py`. Time zero requests the latest pose.

```python
from tf2_shm import Buffer

with Buffer(domain_id=0, shm_namespace="standalone_demo") as buffer:
    timestamp, position, quaternion_xyzw = buffer.lookup_pose(
        "map", "sensor", timestamp_ns=0, timeout=1.0, return_timestamp=True,
    )
    print(timestamp, position, quaternion_xyzw)
```

Set `PYTHONPATH` and `LD_LIBRARY_PATH` as shown in the [install guide](install.md#native-python)
in both terminals. Run `python3 writer.py` in one terminal, then run
`python3 reader.py` in the other before the writer exits. It prints a timestamp,
the current position, and the rotation quaternion.

The C++ and Python examples use the same namespace and frame names. You can
run the C++ writer with the Python reader or the Python writer with the C++
reader. [Native Python API](../tf2_shm_py/README.md)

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
