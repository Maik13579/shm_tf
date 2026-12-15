# Get started without ROS

On Linux, one process owns the transform graph. Other processes open the
same shared memory to read or write transforms. Choose how to run the owner.

| If you want to… | Start here |
| --- | --- |
| Run a server from YAML | [Standalone server](../../tf2_shm_server/README.md) |
| Keep the graph in an existing application | [C](c.md), [C++](cpp.md), [Python](python.md) or [Rust](rust.md) |
| Read an existing graph | Open a [buffer](../api/README.md#native) with the same domain, prefix and namespace. |

## Try a lookup in Python

[Build the core and Python bindings](install.md) and set the library paths
in both terminals. This example uses a `GraphWriter` in the first process.
Save this as `owner.py` and run `python3 owner.py`. It keeps one fixed
mount available until you press Ctrl+C.

```python
from time import sleep
from tf2_shm import GraphWriter, InsertStatus

with GraphWriter(domain_id=0, shm_namespace="mount_demo") as owner:
    result = owner.insert("base", "lidar", 0, (1, 0, 0), (0, 0, 0, 1), is_static=True)
    if result.status != InsertStatus.ACCEPTED:
        raise RuntimeError(result.status)
    while True:
        owner.heartbeat()
        sleep(0.5)
```

In the second terminal, ask for the position of the lidar in the base
frame. Save this as `reader.py` and run `python3 reader.py`. The target
frame comes first. Time zero requests the latest pose.

```python
from tf2_shm import Buffer

with Buffer(domain_id=0, shm_namespace="mount_demo") as reader:
    position, _ = reader.lookup_pose("base", "lidar", 0, timeout=1.0)
    print(position)  # [1. 0. 0.]
```

## Choose how to write

| Data | Producer |
| --- | --- |
| Fixed mounts known at startup | Load a [URDF, YAML or JSON model](../model-loaders.md). |
| Updates from the process that owns the graph | Insert directly through `GraphWriter`. |
| Odometry from a separate process with a fixed parent and child | Claim a [direct ring](../direct-writers.md#native-producers). |
| Runtime mounts, new detections or changing parents from another process | Submit to a [transform writer queue](../transform-writers.md). |

The server renews its own heartbeat. An embedded owner must call
`heartbeat()` periodically, even while the sensors are idle. Use the same
time source for dynamic observations and timestamped lookups.

[Native API reference](../api/README.md#native) · [Relay between PCs](../../tf2_shm_relay/README.md)
