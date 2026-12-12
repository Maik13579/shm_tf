# tf2_shm_benchmarks

Compare `tf2_shm` with a standard TF2 buffer in each client and with one TF2 action server shared by many clients. The system tests measure throughput, latency, CPU, and memory with separate processes. Native microbenchmarks isolate the cost of individual lookups.

[C++ and system results](../docs/benchmarks.md) · [Python results](../docs/python-benchmarks.md) · [Deferred transform results](../docs/async-benchmarks.md)

## What the results mean

With 32 C++ clients, standard TF2 and `tf2_shm` both served 3,200 latest lookups/s. Total memory was **223 MiB PSS** for standard TF2 and **87 MiB PSS** for `tf2_shm`. Total CPU use was **0.72** and **0.11 cores**, respectively. The test used six dynamic links at 100 Hz, two static links, and about 1.27 seconds of history per dynamic link. [Client scaling workload and results](../docs/benchmarks.md#ros-client-scaling)

Proportional set size (PSS) divides the cost of shared pages among the processes that use them. The system totals include the publisher, clients, and any separate listener or server. With one or two clients in this workload, standard TF2 used less total memory. [CPU and memory breakdown](../docs/benchmarks.md#cpu-and-memory)

The TF2 action server is a useful comparison when many clients need one history. At higher request rates, check completed requests and errors alongside latency. The [fixed-client rate sweep](../docs/benchmarks.md#fixed-client-rate-sweep) shows where each option begins missing its request schedule.

## Benchmark tools

| Tool                 | What it measures                                                                                                     |
| -------------------- | -------------------------------------------------------------------------------------------------------------------- |
| `tf2_shm_micro`      | Latest, recent, random historical, and two-time lookups. Also compares native point batches with individual queries. |
| `tf2_shm_contention` | Concurrent threads and processes, wake latency, registry attachment, and listener restart.                           |
| `run_system.py`      | C++ or Python client scaling, including process CPU and PSS.                                                         |
| `python_bench.py`    | Python-facing lookup latency with matching message outputs, plus native NumPy batches.                               |
| `tf2_shm_async`      | C++ callback latency, thread count, CPU, and memory with bursts of deferred lookups.                                 |
| `python_async.py`    | The same deferred-lookup workload using Python futures.                                                             |
| `plot.py`            | Plots comparing lookup and resource measurements.                                                                    |

## Workloads to compare

| To measure                          | Workload                                                                                 |
| ----------------------------------- | ---------------------------------------------------------------------------------------- |
| Added cost per C++ client           | 1, 2, 4, 8, 16, and 32 processes, each requesting 100 latest lookups/s.                  |
| Throughput at a fixed client count  | Vary the per-client rate with `--lookup-rates` at a fixed publish rate and graph size.   |
| Lookup cost as history grows        | Random historical lookups with capacities from 128 to 65,536 samples.                    |
| How quickly blocked readers wake    | Four readers wait for a chain with two missing samples, with a 20 ms timeout.            |
| CPU cost of separate Python clients | Use `--client-language python`. The published run gives each client 50 latest lookups/s. |

[Python CPU measurements](../docs/python-benchmarks.md#cpu-use-at-a-fixed-request-rate) · [Native lookup and waiting measurements](../docs/benchmarks.md#local-history-waiting-and-batches)

## Mobile robot workload

Use `--workload mobile` to compare C++ clients on a branched TF tree. Four separate ROS processes publish localization, odometry, joint transforms, and perception. At `--publish-hz 100`, localization publishes `map → odom` at 12.5 Hz, odometry publishes `odom → base_link` at 50 Hz, and the joint publisher updates the camera at 100 Hz and the wheels at 25 Hz. The robot's fixed mounts arrive on `/tf_static`.

During the measured window, perception publishes four new detection frames under `lidar` every half second. Each detection has one timestamped sample. Earlier frame names remain registered, and clients continue looking up transforms as new frames appear. Clients cycle through latest navigation, historical lidar and wheel lookups, and a two-time camera lookup through `map`.

```bash
ros2 run tf2_shm_benchmarks run_system.py --workload mobile \
  --readers 4 --seconds 6 --publish-hz 100 --lookup-rates 25 100
```

`--capacity` sets the camera ring size. Other dynamic rings are sized in proportion to their publish rates, and detections use eight slots each. Stock TF2 and its action server use the camera ring's time span as their cache duration. The runner reports completed lookups, missed slots, failed lookups, worst-client p99 latency, and total CPU and PSS. Resource totals include the four publishers and any listener or action server.

In one six-second run on an Intel Core i5-12500H with ROS 2 Jazzy and Cyclone DDS, 16 clients each requested 100 lookups/s. Both local buffers completed every lookup. The action server completed 505 lookups/s, with 6,552 missed slots and 18 failed requests over the measurement window.

| Metric                   |      `tf2_shm` | Standard TF2 | TF2 action server |
| ------------------------ | -------------: | -----------: | ----------------: |
| Completed lookups/s      |      **1,600** |    **1,600** |               505 |
| Worst-client p99 latency |          88 µs |    **60 µs** |            2.00 s |
| Total CPU use            | **0.15 cores** |   0.56 cores |        6.41 cores |
| Total memory (PSS)       |   **65.8 MiB** |    118.1 MiB |         169.4 MiB |
