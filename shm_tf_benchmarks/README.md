# shm_tf_benchmarks

Compare `shm_tf` with a standard TF2 buffer in each client and with one TF2 action server shared by many clients. The system tests measure throughput, latency, CPU, and memory with separate processes. Native microbenchmarks isolate the cost of individual lookups.

[C++ and system results](docs/benchmarks.md) · [Python results](docs/python-benchmarks.md) · [Deferred transform results](docs/async-benchmarks.md)

## What the results mean

With 32 C++ clients on one ROS 2 Jazzy host, `shm_tf` and standard TF2 each served 3,200 latest lookups/s. Total memory was **89.4 MiB PSS** for `shm_tf` and **224.7 MiB PSS** for standard TF2. CPU use was **0.174** and **0.773 cores**, respectively. [Client scaling workload and results](docs/benchmarks.md#ros-client-scaling)

Proportional set size (PSS) divides the cost of shared pages among the processes that use them. The system totals include the publisher, clients, and any separate listener or server. Standard TF2 used less memory with one or two clients because the shared-memory listener adds a fixed cost. [CPU and memory breakdown](docs/benchmarks.md#cpu-and-memory)

The TF2 action server is a useful comparison when many clients need one history. At higher request rates, check completed requests and errors alongside latency. The [fixed-client rate sweep](docs/benchmarks.md#fixed-client-rate-sweep) shows where each option begins missing its request schedule.

**Adding frames at runtime.** When adding 1,000 frames one at a time, the reader took a median of 2.90 µs to resolve each new frame. [Graph update benchmark](docs/benchmarks.md#graph-updates)

**Deferred Python lookups.** With 128 pending requests across eight links, `shm_tf` delivered callbacks in **3.39 ms at p50** and **6.41 ms at p99**, measured from publication. [Deferred transform results](docs/async-benchmarks.md)

## Benchmark tools

| Tool                 | What it measures                                                                                                     |
| -------------------- | -------------------------------------------------------------------------------------------------------------------- |
| `shm_tf_micro`      | Latest, recent, random historical, and two-time lookups. Also compares native point batches with individual queries. |
| `shm_tf_contention` | Concurrent threads and processes, wake latency, registry attachment, and listener restart.                           |
| `delivery_bench.py` | [DDS and TCP relay delivery](docs/delivery.md) with the same ROS broadcaster, listeners and reader workload. |
| `shm_tf_relay_bench` | [Local and relayed delivery](../shm_tf_relay/README.md#loopback-benchmark) with two to four simulated PCs. |
| `lookup_bench.py` | [Direct and service lookups](../shm_tf_client/README.md#benchmark) in otherwise identical C++ or Python ROS nodes. |
| `run_system.py`      | C++ or Python client scaling, including process CPU and PSS.                                                         |
| `python_bench.py`    | Python-facing lookup latency with matching message outputs, plus native NumPy batches.                               |
| `cloud_bench.py`     | C++ and Python `PointCloud2` transforms through the standard TF2 message API.                                        |
| `shm_tf_async`      | C++ callback latency, thread count, CPU, and memory with bursts of deferred lookups.                                 |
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
ros2 run shm_tf_benchmarks cloud_bench.py \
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

| 1,000-point cloud |  C++ TF2 | C++ `shm_tf` | Python TF2 | Python `shm_tf` |
| ----------------- | -------: | -----------: | ---------: | --------------: |
| Static p50        |  2.34 µs |      1.57 µs |  137.09 µs |       141.47 µs |
| Dynamic p50       |  2.37 µs |      1.72 µs |  148.08 µs |       140.58 µs |
| Waiting p50       | 10.27 ms |     10.00 ms |   20.96 ms |         9.99 ms |
| Waiting p99       | 20.57 ms |     10.38 ms |   22.12 ms |        10.62 ms |

In the 1,000-point waiting case, C++ processed 72.7 clouds/s with TF2 and 100.0 with shared memory. Python processed 47.5 and 100.0 clouds/s, respectively. In C++, client CPU time per cloud was 378.58 µs with TF2 and 81.68 µs with shared memory. In Python, it was 2.56 ms with TF2 and 663.89 µs with shared memory.

With a ready static transform and 100,000 points, C++ p50 was 971.62 µs for TF2 and 998.95 µs for shared memory. Python p50 was 10.19 ms and 10.48 ms, respectively. Both backends use the same TF2 cloud conversion in each language.

## Mobile robot workload

Use `--workload mobile` to compare C++ clients on a branched TF tree. Four separate ROS processes publish localization, odometry, joint transforms, and perception. At `--publish-hz 100`, localization publishes `map → odom` at 12.5 Hz, odometry publishes `odom → base_link` at 50 Hz, and the joint publisher updates the camera at 100 Hz and the wheels at 25 Hz. The robot's fixed mounts arrive on `/tf_static`.

During the measured window, perception publishes four new detection frames under `lidar` every half second. Each detection has one timestamped sample. Earlier frame names remain registered, and clients continue looking up transforms as new frames appear. Clients cycle through latest navigation, historical lidar and wheel lookups, and a two-time camera lookup through `map`.

```bash
ros2 run shm_tf_benchmarks run_system.py --workload mobile \
  --readers 4 --seconds 6 --publish-hz 100 --lookup-rates 25 100
```

`--capacity` sets the camera ring size. Other dynamic rings are sized in proportion to their publish rates, and detections use eight slots each. Stock TF2 and its action server use the camera ring's time span as their cache duration. The runner reports completed lookups, missed slots, failed lookups, worst-client p99 latency, and total CPU and PSS. Resource totals include the four publishers and any listener or action server.

On an Intel Core i5-12500H with ROS 2 Jazzy and Cyclone DDS, 16 clients each requested 100 lookups/s for six seconds. The `shm_tf` column shows medians of three runs. All 28,800 shared-memory lookups completed on schedule. Each TF2 column shows one run. Worst-client p99 is the highest p99 among the 16 clients in each run.

| Metric                   |    `shm_tf` | Standard TF2 | TF2 action server |
| ------------------------ | ----------: | -----------: | ----------------: |
| Completed lookups/s      |       1,600 |        1,600 |             533.7 |
| Worst-client p99 latency |    58.76 µs |     46.65 µs |            2.00 s |
| Total CPU use            | 0.138 cores |  0.529 cores |       6.508 cores |
| Total memory (PSS)       |    68.7 MiB |    119.6 MiB |         172.5 MiB |
| Missed slots             |           0 |            0 |             6,380 |
| Failed lookups           |           0 |            0 |                18 |

```bash
ros2 run shm_tf_benchmarks run_system.py --workload mobile --backends shared \
  --readers 16 --seconds 6 --publish-hz 100 --lookup-rates 100
```

## Transform writer batches

```bash
ros2 run shm_tf_benchmarks shm_tf_transform_writer 100 300
ros2 run shm_tf_benchmarks shm_tf_transform_writer 1000 3000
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

|   Rate | Children | Parent      | Submit p50 | Lookup p50 | Lookup p99 |
| -----: | -------: | ----------- | ---------: | ---------: | ---------: |
| 100 Hz |        1 | Fixed       |       13.8 |        113 |        263 |
| 100 Hz |        1 | Alternating |       13.0 |        150 |        317 |
| 100 Hz |       16 | Fixed       |       13.7 |        156 |        259 |
| 100 Hz |       16 | Alternating |       13.4 |        167 |        335 |
| 100 Hz |       64 | Fixed       |       18.9 |        233 |        468 |
| 100 Hz |       64 | Alternating |       19.4 |        251 |        450 |
|  1 kHz |        1 | Fixed       |        2.0 |         47 |        174 |
|  1 kHz |        1 | Alternating |        4.4 |         68 |        222 |
|  1 kHz |       16 | Fixed       |        8.3 |         62 |        210 |
|  1 kHz |       16 | Alternating |        2.6 |         61 |        209 |
|  1 kHz |       64 | Fixed       |       13.5 |        104 |        269 |
|  1 kHz |       64 | Alternating |       15.1 |        113 |        290 |

All 59,400 measured batches completed. All 5,400 batches at 100 Hz finished
on schedule. At 1 kHz, 20 of 54,000 batches finished after their next
scheduled start. A late batch still delivered its samples. These runs
exercise [queued writers](../docs/transform-writers.md) with one producer.
For a fixed edge where the producer needs to commit synchronously, see
[direct writers](../docs/direct-writers.md).
