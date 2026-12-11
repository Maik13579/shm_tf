# Python buffer comparison

The TF2 action server is the closest architectural comparison to `tf2_shm`. Both let many nodes use one transform history. Python's standard TF2 buffer keeps its own history in each client. The action client sends each lookup over ROS, and the shared-memory client reads the history locally.

All three Python APIs returned `TransformStamped`. A separate publisher ran an eight-edge chain at 100 Hz with about 10 seconds of retained history. Each workload issued 1,024 requests on the same x86-64 Jazzy host using Python 3.12 and Cyclone DDS on loopback. The action case used Jazzy's Python `BufferClient`, with its check frequency set to 1 kHz, and the C++ `BufferServer`. [Jazzy action client implementation](https://raw.githubusercontent.com/ros2/geometry2/jazzy/tf2_ros_py/tf2_ros/buffer_client.py)

| Workload                                     | Shared memory | Standard TF2 buffer | TF2 action server |
| -------------------------------------------- | ------------: | ------------------: | ----------------: |
| Latest, median                               |   **10.5 µs** |             27.6 µs |           9.57 ms |
| Historical, median                           |   **28.6 µs** |             29.5 µs |          14.65 ms |
| Two-time, median                             |   **14.5 µs** |             36.5 µs |          15.04 ms |
| Latest with four caller threads, median      |   **11.6 µs** |             27.4 µs |          47.62 ms |
| Latest with four caller threads, p99         |        202 µs |          **115 µs** |          94.53 ms |
| Latest with one caller, p99                  |   **34.8 µs** |             56.3 µs |          38.11 ms |
| Latest with one caller, successful lookups/s |    **74,911** |              31,054 |                88 |

All measured requests succeeded. Each backend ran separately. The results describe one short run and can vary with CPU scheduling and DDS configuration.

## CPU use at a fixed request rate

One or eight independent Python processes each requested 50 latest transforms per second for eight seconds. The publisher, history length, host, and action client settings matched the latency comparison above. Each backend ran separately in three trials. CPU use is the median across trials, measured from second 1 to second 7 using process user and system time. One core means one fully occupied logical CPU. Total CPU includes the publisher, the clients, and any separate listener or server.

| Clients | Metric               | Shared memory | Standard TF2 buffer | TF2 action server |
| ------: | -------------------- | ------------: | ------------------: | ----------------: |
|       1 | Python client cores  |     **0.012** |               0.104 |             0.319 |
|       1 | Total cores          |     **0.048** |               0.120 |             0.386 |
|       1 | Successful lookups/s |        **50** |              **50** |            **50** |
|       8 | Python client cores  |     **0.100** |               0.885 |             8.219 |
|       8 | Total cores          |     **0.135** |               0.909 |             8.446 |
|       8 | Successful lookups/s |       **400** |             **400** |               146 |

At eight clients, shared memory used about 85% less total CPU than standard TF2 at the same completed rate. The action clients skipped request slots when earlier lookups ran past their schedule. Every attempted lookup succeeded.

The system benchmark supports this workload with `--client-language python`. The separate `python_bench.py` benchmark measures lookup latency and NumPy batch operations. [Benchmark package](../tf2_shm_benchmarks/README.md)
