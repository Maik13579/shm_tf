# What TF2 and tf2_shm do

A frame is a coordinate system with a name. A robot might use `map` for the
world, `base_link` for its body, and `lidar` for a sensor. A transform gives
the position and orientation of one frame relative to another. TF2 follows
these relationships to convert points, poses, and other data between frames.
[ROS 2 introduction to TF2](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Tf2.html)

![A frame tree links map to odom, odom to base_link, and base_link to lidar. The lidar mount is fixed.](images/tf-frame-tree.png)

The arrows show parent-to-child relationships. To express a point from the
lidar in `map`, TF2 composes the transforms along the path from `lidar` back
to `map`. The fixed sensor mount is a **static transform**. The position and
orientation of the robot change, so the other links in this example are
**dynamic transforms**. TF2 keeps recent dynamic samples so you can use the
robot’s pose at the time the sensor recorded the point.

## Where shared memory fits

In ROS 2, broadcasters publish transforms on `/tf` and `/tf_static`. A
`TransformListener` receives those messages and fills a buffer. An application
uses the buffer to look up a transform between two frames at a given time or
request the latest available transform.

With `tf2_shm`, one listener fills a shared-memory history for applications
on the same Linux host. The applications read that history directly. Existing
publishers can keep publishing TF. Programs without ROS can use a native
writer to supply the history and native C, C++, Python, or Rust readers to query it.

![ROS TF broadcasters send transforms to one listener. The listener writes a shared history that C, C++, and Python clients read.](images/tf-shared-history.png)

Readers can look up the latest or a historical transform, and wait for one
that hasn’t arrived yet. The ROS wrappers expose TF2-style APIs that work with
ROS timestamps and messages. The project also provides a CLI and viewers for
RViz and rqt. On the publishing side, a local producer can append directly to
a configured fixed-parent edge to make new samples available sooner.
[Direct writers](direct-writers.md)

## Which setup fits my robot?

| What you need | Start here |
| --- | --- |
| Several processes on one PC need TF | [One listener and local buffers](ros/README.md) |
| The controller or localization node should make TF available immediately | [Direct writers](direct-writers.md) and [adapted packages](../adapted/README.md) |
| An existing topic already carries odometry, poses or transforms | [ROS message bridge](../tf2_shm_bridge/README.md) |
| Several PCs on one robot each need local lookups | [Relay selected edges over TCP](distributed.md) |
| A node cannot open the shared memory and only needs occasional lookups | [ROS lookup provider and service clients](../tf2_shm_client/README.md) |
| Try an existing binary without rebuilding | [Experimental preload adapters](../tf2_shm_preload/README.md) |
| Run a graph without ROS or a custom owner process | [Standalone server](../tf2_shm_server/README.md) |
| A producer discovers new child names or changes parents | [Transform writers](transform-writers.md) |
| Applications run without ROS | [Native C](native/c.md), [C++](native/cpp.md) or [Python](native/python.md) |

A standard TF2 buffer can be simpler for a few clients or when you need a
writable `tf2_ros::Buffer`. The standard TF2 action server also supports remote
queries. See the [benchmark comparisons](../tf2_shm_benchmarks/README.md).

## How the pieces fit together

```mermaid
flowchart LR
  subgraph A["Control PC"]
    TF["/tf and /tf_static"] --> L["Listener"]
    L -->|owns| H["Shared history"]
    D["Controller or bridge"] -->|direct write| H
    H --> B["Local buffers"]
    H <--> R["Relay"]
    H --> P["Lookup provider"]
  end
  subgraph N["Navigation PC"]
    S["Relay"] <--> T["Local shared history"]
    T --> C["Local buffers"]
  end
  R <-->|TCP| S
  P <-->|ROS services| X["Client without shared memory"]
```

Each PC has its own graph owner. A relay copies selected dynamic edges into
that PC's history so local lookups can continue during a disconnect. A service
client sends each query to the host that owns the history. You can use either
option independently. [Try the two-PC example](examples/README.md).

Publish dynamic samples in timestamp order for each child frame. The shared
history drops older samples and keeps the first transform received for a given
timestamp. [TF2 behavior](shared-memory-protocol.md#tf2-behavior)

[Getting started](getting-started.md) · [Architecture](architecture.md) · [Benchmark results](../tf2_shm_benchmarks/README.md)
