# tf2_shm

`tf2_shm` lets C++ and Python applications on the same Linux host share a ROS 2 transform history. A listener receives `/tf` and `/tf_static`. Clients read transforms directly from shared memory, so each application can skip its own TF subscription and history. Your existing TF publishers work as usual.

[Getting started](docs/getting-started.md) · [Architecture](docs/architecture.md) · [CLI reference](tf2_shm_cli/README.md)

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
| Median latest lookup |    **10.3 µs** |      10.5 µs |
| Total CPU use        | **0.11 cores** |   0.72 cores |
| Total memory (PSS)   |     **87 MiB** |      223 MiB |

Memory includes the clients, publisher, and any separate listener. It is measured as proportional set size (PSS), which divides the cost of shared pages such as libraries among the processes that use them. With one or two clients in this test, standard TF2 used less total memory.

History size matters. In a separate single-link test with 65,536 samples, median random lookup took **677 ns** with a shared-memory frame handle and **101 µs** with `tf2::BufferCore`. [C++ benchmarks and test conditions](docs/benchmarks.md)

### Python

- **Latest `TransformStamped` lookup.** Median latency was **10.5 µs** with `tf2_shm`, **27.6 µs** with standard TF2, and **9.57 ms** through the TF2 action server.
- **Eight Python client processes.** Both local buffers completed 400 lookups/s. Total CPU use was **0.14 cores** with `tf2_shm` and **0.91 cores** with standard TF2.

[C++ and Python benchmark tools](tf2_shm_benchmarks/README.md) · [Python results and test conditions](docs/python-benchmarks.md)

## Packages

| Package                                            | What it provides                                                         |
| -------------------------------------------------- | ------------------------------------------------------------------------ |
| [tf2_shm_core](tf2_shm_core/README.md)             | Native C++ reader, writer, and transform math.                           |
| [tf2_shm_ros](tf2_shm_ros/README.md)               | ROS 2 listener, diagnostics, and TF2 C++ compatibility.                  |
| [tf2_shm_py](tf2_shm_py/README.md)                 | Python lookups, NumPy outputs, and an optional ROS message wrapper.      |
| [tf2_shm_cli](tf2_shm_cli/README.md)               | `ros2 tf2_shm` commands for inspecting frames and looking up transforms. |
| [tf2_shm_benchmarks](tf2_shm_benchmarks/README.md) | Comparisons with standard TF2 and the TF2 action server.                 |

## Compatibility

- Targets Linux on x86-64 and ARM64. The listener and compatibility wrappers use ROS 2. Native C++ and Python clients can read the buffer without initializing ROS. [CI matrix](.github/workflows/ros2.yml)
- The C++ wrapper implements TF2’s buffer interfaces and supports `tf2_ros::MessageFilter`. The Python ROS wrapper supports TF2 lookup, transform, and async methods. Code that writes transforms or requires a concrete `tf2_ros::Buffer` needs an adapter.

[Apache License 2.0](LICENSE)
