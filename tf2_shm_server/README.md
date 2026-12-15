# tf2_shm_server

Run one shared transform graph on a Linux host without ROS or a custom
`GraphWriter` application. The server loads static mounts, reserves direct
rings, drains writer queues and keeps the graph heartbeat alive. C, C++, Python
and Rust clients read the same local shared memory. Lookups make no request
to the server.

Choose one owner for each namespace. Use this server for native producers,
the [ROS listener](../tf2_shm_ros/README.md) to also receive `/tf` and
`/tf_static`, or embed [GraphWriter](../docs/api/cpp.md#graph-writer)
when an application manages the graph itself.

## Run the example

After [installation](#build-without-ros), run from the repository root.

```bash
tf2_shm_server --config tf2_shm_server/config/robot.yaml
```

Wait for the `Ready` line. The [example](config/robot.yaml) loads a
[camera mount](config/mounts.yaml) and reserves two odometry and localization
edges plus one perception queue. The reserved rings start empty.

In another terminal with the [native Python bindings](../docs/native/install.md#native-python)
installed, send one odometry sample and one detection. The lookup combines
both samples with the mount to locate the tag in odometry coordinates.

```python
from tf2_shm import Buffer, DirectRingWriter, EnqueueStatus, InsertStatus, TransformWriter

identity = (0, 0, 0, 1)
stamp = 1_000_000_000
with DirectRingWriter("odom", "base_link") as base, TransformWriter("perception") as camera:
    status = base.insert(stamp, (1, 0, 0), identity)
    if status not in (InsertStatus.ACCEPTED, InsertStatus.DUPLICATE):
        raise RuntimeError(status)
    queued = camera.try_enqueue("camera", "tag_42", stamp, (2, 0, 0), identity)
    if queued != EnqueueStatus.QUEUED:
        raise RuntimeError(queued)
    with Buffer() as reader:
        position, _ = reader.lookup_pose("odom", "tag_42", stamp, timeout=1.0)
        print(position)  # x = 3.2, y = 0, z = 0.5
```

The timeout lets the queue worker publish the observation. The direct write
and the model are already visible. See the [C](../docs/api/c.md),
[C++](../docs/api/cpp.md) and [Python](../docs/api/python.md) APIs.

## Configuration

Use one YAML document. Omit unused groups. The server reads it once at
startup, rejects unknown and duplicate keys, and exits on a configuration
or model error. This example shows the optional settings alongside the
defaults for the namespace and graph.

```yaml
common:
  shm_prefix: tf2_shm
  shm_namespace: default
  # domain_id: 0
buffer:
  max_frames: 4096
  default_capacity: 1024
  max_shm_bytes: 0
  preallocate_configured: false
  capacities:
    base_link: 2048
  direct_writers:
    base_link: odom
  transform_writers:
    perception:
      child_prefixes: ["tag_", "object_"]
      queue_capacity: 128
      ring_capacity: 32
      max_children: 512
model:
  files: [mounts.yaml]
  frame_prefix: ""
```

- **Namespace.** Clients must share the same memory namespace, prefix and
  domain ID. If omitted, the domain comes from `ROS_DOMAIN_ID` or defaults
  to zero. Set the same value in every process.
- **Storage.** Capacities count samples and must be powers of two.
  `capacities` overrides the default per child. `preallocate_configured`
  reserves those rings at startup. A zero byte budget removes the configured
  limit. The available space in `/dev/shm` still limits the graph.
- **[Direct writers](../docs/direct-writers.md).** Map each child to a fixed
  parent for a dynamic edge. Its single producer writes directly into the ring.
- **[Transform writers](../docs/transform-writers.md).** Reserve disjoint
  child prefixes for processes that send static or dynamic transforms.
  Queue submission is asynchronous. A full queue refuses new submissions.
- **[Models](../docs/model-loaders.md).** Relative file paths start at the
  configuration file's directory. Files load in order and the last definition
  of each child wins. Model children must be distinct from writer reservations.
  The prefix applies only to names in model files.

Stop with Ctrl+C or SIGTERM. Restarting creates a new graph and reloads the
model files. Reopen producer handles and resend runtime transforms, including
static mounts sent through a queue. The [TCP relay](../tf2_shm_relay/README.md)
runs separately if several PCs need to exchange dynamic transforms.

## Build without ROS

Install the [core](../docs/native/install.md#c-core) and
[model library](../docs/model-loaders.md#build-without-ros) into the same
prefix first. Server configuration requires yaml-cpp. The example uses the
YAML model loader. URDF and JSON support depend on the enabled model parsers.

```bash
prefix="$PWD/build/standalone/install"
cmake -S tf2_shm_server -B build/standalone/server \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$prefix" \
  -DCMAKE_INSTALL_PREFIX="$prefix"
cmake --build build/standalone/server --parallel
ctest --test-dir build/standalone/server --output-on-failure
cmake --install build/standalone/server
export PATH="$prefix/bin:$PATH"
tf2_shm_server --config "$prefix/share/tf2_shm_server/config/robot.yaml"
```
