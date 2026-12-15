# Transform writers

A camera process can publish its static mount once, then stream AprilTag
poses as it detects them. A single native `TransformWriter` sends both kinds
of transform to the graph owner through a bounded shared-memory queue.
The owner allocates storage, registers new children and updates parents.
Existing readers use the same lookup API. Neither process needs ROS.

| Producer | Which path fits? |
| --- | --- |
| Odometry with a known, fixed `odom → base_link` edge | Use a [direct writer](direct-writers.md) for the shortest path to readers. |
| A sensor driver that knows its mount at runtime | Use `try_enqueue_static` once per graph owner instance. |
| Static transforms already known at startup | Use the [model loaders](model-loaders.md) to reload them on every restart. |
| A detector with changing parents or new child IDs on this machine | Use a transform writer if you control the producer and can reserve child prefixes. |
| An existing TF publisher with arbitrary names | Keep publishing TF to the listener. |
| Detections from another PC | [Relay dynamic samples](distributed.md#relay-dynamically-discovered-children) by child prefix. |

## Reserve a queue

Give each independent producer a separate queue. Multiple cameras reporting
the same tag IDs need one producer that combines their observations.
Choose one owner for the namespace.

### Native server

Save `camera.yaml` and start the [server](../tf2_shm_server/README.md)
with `tf2_shm_server --config camera.yaml`. The server handles the heartbeat.

```yaml
buffer:
  transform_writers:
    camera:
      child_prefixes: ["tag_", "camera/"]
      queue_capacity: 128
      ring_capacity: 32
      max_children: 512
```

### ROS 2 listener

Use [the listener configuration](ros/listener-configuration.md#reserve-child-prefixes-for-queued-transforms)
to reserve the same queue. The listener ignores matching children on
`/tf` and `/tf_static`, including when the producer is offline. The producer
can still publish those transforms for other TF users.

### Queue settings

* Prefixes match the beginning of a **child** name literally. `tag_` matches
  `tag_42` and `tag_left`. Parents can change. Overlapping prefixes and
  conflicts with direct children prevent startup.
* `queue_capacity` counts pending **samples**, including all members of a
  batch. The default is 128. Use a power of two large enough for a burst.
* `ring_capacity` controls history **per dynamic child**. Zero inherits the graph
  default. An exact child entry in `buffer.capacities` takes precedence.
* `max_children` limits the total number of static and dynamic children.
  Zero leaves only the global frame and memory limits. IDs remain allocated
  across time resets. Distinct parent names also consume registry entries.
* Queue names are 1–48 letters, digits, underscores or hyphens. The producer
  needs write access to shared memory and the owner's domain, namespace
  and prefix. Use the same user account for both processes.

## Send a mount and a detection

Use `try_enqueue_static(parent, child, pose)` in C++ for a mount that is
valid at every query time. Static updates use the same packed storage as
loaded models. Repeating an identical pose is a duplicate. A replacement
applies at all times. A child keeps its original static or dynamic type
for the lifetime of the graph. Use distinct child names for model files
and reserved queues, even when both contribute to the same transform chain.

This Python example works with either owner above. Supply the sensor stamp
in nanoseconds using the same clock as other transforms.

```python
from tf2_shm import Buffer, TransformWriter, EnqueueStatus

with TransformWriter("camera") as camera, Buffer() as reader:
    status = camera.try_enqueue_static("base", "camera/front", (0, 0, 1), (0, 0, 0, 1))
    if status != EnqueueStatus.QUEUED:
        raise RuntimeError(status)
    status = camera.try_enqueue("camera/front", "tag_42", 100, (1, 0, 0), (0, 0, 0, 1))
    if status != EnqueueStatus.QUEUED:
        raise RuntimeError(status)
    print(reader.can_transform("base", "tag_42", 100, timeout=1.0))
```

The C++ example mixes a static mount and a dynamic detection in one batch.
The last field of each update is `is_static`. Stop the example server or
listener first because this program creates its own graph owner. A
long-running owner must call `heartbeat()` periodically, even while idle.

```cpp
#include <tf2_shm_core/buffer.hpp>
#include <tf2_shm_core/transform_writer.hpp>
#include <chrono>

int main()
{
  tf2_shm::WriterOptions options;
  options.transform_writers["camera"] = {{"tag_", "camera/"}, 128, 32, 512};
  tf2_shm::GraphWriter owner(options);
  tf2_shm::TransformWriter camera(options, "camera");
  tf2_shm::Buffer reader;
  const auto status = camera.try_enqueue_batch({
    {"base", "camera/front", 0, {}, true},
    {"camera/front", "tag_42", 100, {}, false}});
  if (status != tf2_shm::EnqueueStatus::queued) {return 1;}
  return reader.lookupTransform("base", "tag_42", 100, std::chrono::seconds(1)).status
         == tf2_shm::Status::ok ? 0 : 2;
}
```

## Handle backpressure and shutdown

`queued` means the producer submitted the sample. Readers may still have to
wait for insertion. The graph owner checks each sample independently for
ownership, timestamp order and available resources. For instance, submitting
`car_1` to the camera queue above can succeed at the producer and be rejected
by the owner.

Batch admission is all or nothing. The owner processes up to 32 samples
from each queue per turn, so readers can see part of a large batch before
the rest. For example, a detector sending two batches of 40 detections
before the owner drains them needs 80 free slots. A capacity of 128
covers that burst. Set `ring_capacity` separately for the history per child.

| C++ result | What to do |
| --- | --- |
| `queued` | Allow time for the owner to insert the data before looking it up. |
| `full` | Pending samples are intact. Drop this observation or retry the batch later. |
| `invalid` | Check frame names, pose and batch size. A batch larger than the queue can never fit. |
| `busy` | A reset interrupted submission. Check the clock before retrying. |
| `listener_unavailable` | Check the owner process and its heartbeat. |
| `stale_handle` | Open a fresh handle against the replacement owner. |

Serialize calls on a producer handle. A second producer cannot claim the
queue until the first exits or closes its handle.

Inserted static transforms survive producer exit and dynamic clock resets.
A reset can discard pending samples of either kind. Owner shutdown also
discards pending work. After an owner restart, reopen the handle and
resubmit the static transforms.

Check `queue_stats()` on an embedded owner or the ROS listener diagnostics.
Each batch member counts as one sample. A rise in
`refused` means the producer could not submit data. A rise in `rejected`
means the owner processed a sample without inserting it, for example a
duplicate or a child outside its assigned prefix. Compare `high_water` with
capacity to see whether a burst filled the queue. [Trace queue delays](tracing.md#transform-writer-queues)
to distinguish waiting for the worker from inserting into the graph.

[Native C](api/c.md#transform-writers) · [C++](api/cpp.md#transform-writers) ·
[Python](api/python.md#transform-writers) · [Rust](native/rust.md#queue-a-detection) · [Benchmark](../tf2_shm_benchmarks/README.md#transform-writer-batches)
