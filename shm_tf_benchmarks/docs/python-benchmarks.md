# Python buffer comparison

The TF2 action server is the closest architectural comparison to `shm_tf`. Both let many nodes use one transform history. Python's standard TF2 buffer keeps its own history in each client. The action client sends each lookup over ROS, and the shared-memory client reads the history locally.

All three Python APIs returned `TransformStamped`. A separate publisher ran an eight-edge chain at 100 Hz with about 10 seconds of retained history. Each workload issued 1,024 requests on the same x86-64 Jazzy host using Python 3.12 and Cyclone DDS on loopback. The action case used Jazzy's Python `BufferClient`, with its check frequency set to 1 kHz, and the C++ `BufferServer`. [Jazzy action client implementation](https://raw.githubusercontent.com/ros2/geometry2/jazzy/tf2_ros_py/tf2_ros/buffer_client.py)

| Workload                                     | Shared memory | Standard TF2 | TF2 action server |
| -------------------------------------------- | ------------: | -----------: | ----------------: |
| Latest, median                               |       9.10 µs |      9.86 µs |           7.74 ms |
| Historical, median                           |      10.10 µs |     10.89 µs |          13.62 ms |
| Two-time, median                             |      12.44 µs |     13.18 µs |          13.92 ms |
| Latest with four caller threads, median      |      10.85 µs |     10.42 µs |          37.46 ms |
| Latest with four caller threads, p99         |     223.24 µs |     35.20 µs |          76.48 ms |
| Latest with one caller, p99                  |      15.00 µs |     17.84 µs |          31.76 ms |
| Latest with one caller, successful lookups/s |       105,060 |       92,254 |               110 |

All measured requests succeeded. The two local buffers ran five times each in alternating order. The table shows medians across runs. Four-thread p99 varied from 32.84 µs to 1.79 ms for shared memory and from 26.54 µs to 48.81 µs for standard TF2. The action server ran once.

## CPU use at a fixed request rate

One or eight independent Python processes each requested 50 latest transforms per second for eight seconds. The publisher, history length, host, and action client settings matched the latency comparison above. Each backend ran separately in three trials. CPU use is the median across trials, measured from second 1 to second 7 using process user and system time. One core means one fully occupied logical CPU. Total CPU includes the publisher, the clients, and any separate listener or server.

| Clients | Metric               | Shared memory | Standard TF2 | TF2 action server |
| ------: | -------------------- | ------------: | -----------: | ----------------: |
|       1 | Python client cores  |         0.015 |        0.101 |             0.276 |
|       1 | Total cores          |         0.059 |        0.124 |             0.352 |
|       1 | Successful lookups/s |            50 |           50 |                50 |
|       8 | Python client cores  |         0.121 |        0.911 |             8.611 |
|       8 | Total cores          |         0.162 |        0.938 |             8.858 |
|       8 | Successful lookups/s |           400 |          400 |               166 |

At eight clients, shared memory used 82.7% less total CPU than standard TF2 at the same completed rate. Every attempted lookup succeeded. The action clients skipped request slots when earlier lookups ran past their schedule.

The system benchmark supports this workload with `--client-language python`. The separate `python_bench.py` benchmark measures lookup latency and NumPy batch operations. [Benchmark package](../README.md)
