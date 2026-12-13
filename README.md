# tf2_shm

`tf2_shm` lets C, C++, and Python applications on the same Linux host share a transform history. The ROS 2 listener receives `/tf` and `/tf_static`. Clients read transforms directly from shared memory, so each application can skip its own TF subscription and history. Your existing TF publishers work as usual.

[Getting started](docs/getting-started.md) · [Architecture](docs/architecture.md) · [CLI reference](tf2_shm_cli/README.md)

**Working without ROS?** Install the native library and try the standalone
[C](docs/standalone-c.md), [C++](docs/standalone-cpp.md), or [Python](docs/standalone-python.md) examples.

> [!IMPORTANT]
> Publish dynamic TF in timestamp order **for each child frame**. The listener drops
> samples older than that child’s latest sample and keeps the first transform it
> receives for a given timestamp. [TF2 behavior](docs/shared-memory-protocol.md#tf2-behavior)

## When to use it

| Choose              | When it fits                                                                                       |
| ------------------- | -------------------------------------------------------------------------------------------------- |
| `tf2_shm`           | Many local processes need the same TF graph, or you frequently look up older transforms.           |
| Standard TF2 buffer | A few clients need latest transforms, or your code needs a writable or concrete `tf2_ros::Buffer`. |
| TF2 action server   | Clients on different hosts need access to one TF history. Each lookup is a ROS request.            |

## Performance

### C++

In a four-second test, 32 C++ client processes each requested 100 latest transforms per second. The test graph had six dynamic links publishing at 100 Hz and two static links. The configured history was about 1.27 seconds per dynamic link.

| Metric               |      `tf2_shm` | Standard TF2 |
| -------------------- | -------------: | -----------: |
| Completed lookups/s  |      **3,200** |    **3,200** |
| Median latest lookup |     **8.6 µs** |      10.2 µs |
| Total CPU use        | **0.13 cores** |   0.63 cores |
| Total memory (PSS)   |     **88 MiB** |      223 MiB |

Memory includes the clients, publisher, and any separate listener. It is measured as proportional set size (PSS), which divides the cost of shared pages such as libraries among the processes that use them. With one or two clients in this test, standard TF2 used less total memory.

History size matters. In a separate single-link test with 65,536 samples, median random lookup took **592 ns** with a shared-memory frame handle and **74.8 µs** with `tf2::BufferCore`. [C++ benchmark methodology and earlier results](docs/benchmarks.md)

### Python

- **Latest `TransformStamped` lookup.** Median latency was **8.7 µs** with `tf2_shm`, **10.2 µs** with standard TF2, and **7.32 ms** through the TF2 action server.
- **Eight Python client processes.** Both local buffers completed 400 lookups/s. Total CPU use was **0.16 cores** with `tf2_shm` and **0.86 cores** with standard TF2.

[C++ and Python benchmark tools](tf2_shm_benchmarks/README.md) · [Python benchmark methodology and earlier results](docs/python-benchmarks.md)

### Sharing a backend within one process

`use_shared_backend` defaults to `true`. Buffers with matching settings in the same process reuse their local frame graph, mappings, and cached paths. With 32 buffers and 500 frames, sharing reduced local cache heap from **7.35 MiB to 238 KiB**.

With eight threads doing lookups as fast as possible on an Intel Core i5-12500H, peak throughput was **4.2 million lookups/s** with sharing and **32.5 million lookups/s** with private backends. At 8,000 lookups/s, both had about **6.7 µs p99**. If several buffers in one process need more than about 4 million lookups/s, try private backends with `options.use_shared_backend = false` in C++ or `Buffer(use_shared_backend=False)` in Python.

## Packages

| Package                                            | What it provides                                                         |
| -------------------------------------------------- | ------------------------------------------------------------------------ |
| [tf2_shm_core](tf2_shm_core/README.md)             | Native C++ reader, writer, and transform math.                           |
| [tf2_shm_c](tf2_shm_c/README.md)                   | Native C reader and writer.                                              |
| [tf2_shm_ros](tf2_shm_ros/README.md)               | ROS 2 listener, diagnostics, and TF2 C++ compatibility.                  |
| [tf2_shm_py](tf2_shm_py/README.md)                 | Native Python reader and writer, with NumPy outputs for lookups.         |
| [tf2_shm_ros_py](tf2_shm_ros_py/README.md)         | ROS 2 message, time, and async compatibility for Python.                 |
| [tf2_shm_cli](tf2_shm_cli/README.md)               | `ros2 tf2_shm` commands for inspecting frames and looking up transforms. |
| [tf2_shm_rviz](tf2_shm_rviz/README.md)             | Shared-memory frame transformer for RViz.                                |
| [tf2_shm_rqt](tf2_shm_rqt/README.md)               | rqt viewer for the shared-memory TF tree and frame histories.            |
| [tf2_shm_preload](tf2_shm_preload/README.md)       | Experimental runtime adapters for existing C++ and Python TF2 clients.   |
| [tf2_shm_broadcaster_preload](tf2_shm_broadcaster_preload/README.md) | Experimental direct writes from existing C++ TF2 broadcasters. |
| [tf2_shm_benchmarks](tf2_shm_benchmarks/README.md) | Comparisons with standard TF2 and the TF2 action server.                 |

## Compatibility

- Targets Linux on x86-64 and ARM64. The listener and compatibility wrappers use ROS 2. Native C, C++, and Python clients can read and write transforms without ROS. [CI matrix](.github/workflows/ros2.yml)
- The C++ wrapper implements TF2’s buffer interfaces and supports `tf2_ros::MessageFilter`. The Python ROS wrapper supports TF2 lookup, transform, and async methods. Code that writes transforms or requires a concrete `tf2_ros::Buffer` needs an adapter.

[Apache License 2.0](LICENSE)
