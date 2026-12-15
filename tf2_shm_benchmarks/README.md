# tf2_shm_benchmarks

Compare `tf2_shm` with a standard TF2 buffer in each client and with one TF2 action server shared by many clients. The system tests measure throughput, latency, CPU, and memory with separate processes. Native microbenchmarks isolate the cost of individual lookups.

[C++ and system results](docs/benchmarks.md) · [Python results](docs/python-benchmarks.md) · [Deferred transform results](docs/async-benchmarks.md)

## What the results mean

With 32 C++ clients, standard TF2 and `tf2_shm` both served 3,200 latest lookups/s. Total memory was **223 MiB PSS** for standard TF2 and **87 MiB PSS** for `tf2_shm`. Total CPU use was **0.72** and **0.11 cores**, respectively. The test used six dynamic links at 100 Hz, two static links, and about 1.27 seconds of history per dynamic link. [Client scaling workload and results](docs/benchmarks.md#ros-client-scaling)

Proportional set size (PSS) divides the cost of shared pages among the processes that use them. The system totals include the publisher, clients, and any separate listener or server. With one or two clients in this workload, standard TF2 used less total memory. [CPU and memory breakdown](docs/benchmarks.md#cpu-and-memory)

The TF2 action server is a useful comparison when many clients need one history. At higher request rates, check completed requests and errors alongside latency. The [fixed-client rate sweep](docs/benchmarks.md#fixed-client-rate-sweep) shows where each option begins missing its request schedule.

## Benchmark tools

| Tool                 | What it measures                                                                                                     |
| -------------------- | -------------------------------------------------------------------------------------------------------------------- |
| `tf2_shm_micro`      | Latest, recent, random historical, and two-time lookups. Also compares native point batches with individual queries. |
| `tf2_shm_contention` | Concurrent threads and processes, wake latency, registry attachment, and listener restart.                           |
| `delivery_bench.py` | [DDS and TCP relay delivery](docs/delivery.md) with the same ROS broadcaster, listeners and reader workload. |
| `tf2_shm_relay_bench` | [Local and relayed delivery](../tf2_shm_relay/README.md#loopback-benchmark) with two to four simulated PCs. |
| `lookup_bench.py` | [Direct and service lookups](../tf2_shm_client/README.md#benchmark) in otherwise identical C++ or Python ROS nodes. |
| `run_system.py`      | C++ or Python client scaling, including process CPU and PSS.                                                         |
| `python_bench.py`    | Python-facing lookup latency with matching message outputs, plus native NumPy batches.                               |
| `cloud_bench.py`     | C++ and Python `PointCloud2` transforms through the standard TF2 message API.                                        |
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

[Python CPU measurements](docs/python-benchmarks.md#cpu-use-at-a-fixed-request-rate) · [Native lookup and waiting measurements](docs/benchmarks.md#local-history-waiting-and-batches)

## PointCloud2 transforms

Both clients call `buffer.transform(cloud, target_frame)` with stamped clouds containing float32 XYZ and intensity fields. Each trial checks the transformed coordinates, output frame and stamp, and intensity before measuring.

```bash
ros2 run tf2_shm_benchmarks cloud_bench.py \
  --points 1 1000 10000 100000 --samples 600 --wait-samples 80 --trials 3
```

The runner starts an isolated TF publisher and a shared-memory listener. It measures warmed-up calls, including the cloud conversion and output allocation, and reports p50, p95, and p99 latency, clouds/s, points/s, and client CPU time per call. A lookup-only measurement uses the same frame pair and timestamp policy. Use `--language cpp` or `--language python` to run a single API.

| Scenario  | Transform used                                                 |
| --------- | -------------------------------------------------------------- |
| `static`  | A fixed pose at the cloud's timestamp.                         |
| `dynamic` | A moving frame at 100 Hz, queried 100 ms back in its history.  |
| `waiting` | A cloud stamped 5 ms ahead, with a 500 ms lookup timeout.       |

Use `--scenario` to select one or more cases. The waiting latency includes the time until a new TF sample arrives. The benchmark checks that the future transform is initially unavailable and that the wait produces the expected cloud.

These are median trial results on an Intel Core i5-12500H with ROS 2 Jazzy and Cyclone DDS. Each case ran three times.

| 1,000-point cloud |  C++ TF2 | C++ `tf2_shm` |   Python TF2 | Python `tf2_shm` |
| ----------------- | -------: | ------------: | -----------: | ---------------: |
| Static p50        |  2.50 µs |   **1.63 µs** | **140.7 µs** |         141.3 µs |
| Dynamic p50       |  5.29 µs |   **1.69 µs** |     150.7 µs |     **143.8 µs** |
| Waiting p50       | 10.26 ms |  **10.00 ms** |     21.09 ms |     **10.00 ms** |
| Waiting p99       | 20.58 ms |  **10.48 ms** |     22.26 ms |     **10.89 ms** |

For the 1,000-point waiting case, shared memory completed about 100 clouds/s in both languages in the sequential test. Stock TF2 completed about 73 clouds/s in C++ and 47 in Python. Client CPU per cloud fell from 477 µs to 94 µs in C++, and from 2.95 ms to 0.82 ms in Python.

With a ready static transform and 100,000 points, both backends took about 1.17 ms per cloud in C++ and 11.2 ms in Python at p50. Both backends use the same TF2 cloud conversion in each language, and its cost dominates larger clouds.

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

## Transform writer batches

```bash
ros2 run tf2_shm_benchmarks tf2_shm_transform_writer 100 300
ros2 run tf2_shm_benchmarks tf2_shm_transform_writer 1000 3000
```

The two arguments set batches per second and measured batches per case.
The benchmark creates a private owner, producer and reader in one process.
It submits 1, 16 and 64 children per batch, first with a fixed parent and
then alternating parents on every batch. It excludes 20 warmup batches.
The CSV reports producer call duration, time from submission start through
a successful lookup of the last child, and how many batches missed the next
scheduled start. The next batch waits for that lookup, so this measures
round trips with one outstanding batch. Use separate processes to measure
deployment scheduling and transport costs.

### Example results

These are the medians of three Release runs on an Intel Core i5-12500H
with ROS 2 Jazzy. Each run measured three seconds per case. The lookup
columns include the time spent submitting the batch. All times are in µs.

| Rate | Children | Parent | Submit p50 | Lookup p50 | Lookup p99 |
| ---: | ---: | --- | ---: | ---: | ---: |
| 100 Hz | 1 | Fixed | 15.7 | 117 | 308 |
| 100 Hz | 1 | Alternating | 15.5 | 138 | 324 |
| 100 Hz | 16 | Fixed | 18.1 | 141 | 334 |
| 100 Hz | 16 | Alternating | 17.8 | 204 | 344 |
| 100 Hz | 64 | Fixed | 22.9 | 230 | 473 |
| 100 Hz | 64 | Alternating | 22.2 | 263 | 467 |
| 1 kHz | 1 | Fixed | 5.6 | 65 | 219 |
| 1 kHz | 1 | Alternating | 5.8 | 67 | 218 |
| 1 kHz | 16 | Fixed | 9.3 | 77 | 226 |
| 1 kHz | 16 | Alternating | 7.7 | 118 | 219 |
| 1 kHz | 64 | Fixed | 17.6 | 103 | 266 |
| 1 kHz | 64 | Alternating | 17.7 | 140 | 331 |

All 59,400 measured batches completed. Across all six cases, 0 of 5,400
batches at 100 Hz and 9 of 54,000 at 1 kHz finished after their next
scheduled start. A late batch still delivered its samples. These runs
exercise [queued writers](../docs/transform-writers.md) with one producer.
For a fixed edge where the producer needs to commit synchronously, see
[direct writers](../docs/direct-writers.md).
