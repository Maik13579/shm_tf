# Deferred transform benchmarks

These benchmarks measure how quickly callbacks run after a publisher sends the TF they were waiting for. They compare stock TF2, the previous `tf2_shm` worker per request, and the worker shared by requests on the same backend.

## Results

Each process registered a burst of pending requests, waited 10 ms, and published the update. Each request used a distinct timestamp, so requests on the same link still needed separate interpolation. Each run repeated the burst 100 times. The numbers are medians of three runs. Thread count and peak RSS are for the benchmark process, which includes the publisher and executor. The shared-memory listener ran separately. CPU time covers all 100 bursts, including request registration and completion.

### 128 requests across eight links

| API    | Buffer             | Threads during wait | p99 callback | CPU time   | Peak RSS     |
| ------ | ------------------ | ------------------: | -----------: | ---------: | -----------: |
| C++    | Stock TF2          |              **13** |  **2.15 ms** |     0.42 s | **18.9 MiB** |
| C++    | Worker per request |                 141 |      8.53 ms |     1.83 s |     23.3 MiB |
| C++    | Shared worker      |                  14 |      2.49 ms | **0.35 s** |     19.0 MiB |
| Python | Stock TF2          |              **13** |  **4.90 ms** | **0.57 s** | **61.4 MiB** |
| Python | Worker per request |                 141 |     18.89 ms |     3.38 s |     66.9 MiB |
| Python | Shared worker      |                  15 |      6.73 ms |     0.88 s |     62.5 MiB |

### p99 callback latency by workload

| API    | Requests | Links | Stock TF2   | Worker per request | Shared worker |
| ------ | -------: | ----: | ----------: | -----------------: | ------------: |
| C++    |        1 |     1 | **0.53 ms** |            1.12 ms |       1.11 ms |
| C++    |       32 |     1 | **0.69 ms** |            2.89 ms |       1.41 ms |
| C++    |      128 |     1 | **1.37 ms** |            6.86 ms |       2.62 ms |
| C++    |       32 |     8 | **0.95 ms** |            2.54 ms |       1.38 ms |
| C++    |      128 |     8 | **2.15 ms** |            8.53 ms |       2.49 ms |
| Python |        1 |     1 | **0.84 ms** |            1.43 ms |       1.49 ms |
| Python |       32 |     1 | **1.74 ms** |            5.47 ms |       3.06 ms |
| Python |      128 |     1 | **4.33 ms** |           18.55 ms |       7.55 ms |
| Python |       32 |     8 | **2.43 ms** |            6.07 ms |       2.84 ms |
| Python |      128 |     8 | **4.90 ms** |           18.89 ms |       6.73 ms |

Stock TF2 had the lowest C++ p99 in all five workloads. With one request pending, both shared-memory implementations were around 1.1 ms p99. At 128 requests across eight links, the shared worker cut C++ client CPU time from 1.83 to 0.35 seconds and increased completion throughput from about 6,570 to 10,240 callbacks/s. Throughput includes the 10 ms delay between bursts.

The Python rows are from the earlier deferred-wait run. With a single request pending, the shared worker and delivery thread had nearly the same p99 as the per-request worker. With 128 requests across eight links, throughput went from about 3,380 to 7,120 callbacks/s.

The runs took place on December 12, 2026, on an Intel Core i5-12500H with Linux 6.8.0-155, ROS 2 Jazzy, Cyclone DDS, and a GCC 13 Release build. The matched C++ rerun used fixed loopback settings and compared the per-request implementation at commit `f817572` with the shared worker. The earlier Python run used Python 3.12 and the same native lookup library for both wrapper implementations.

## Reproduce the workload

Use an isolated ROS domain. For a shared run, start a separate listener in the benchmark namespace.

```bash
ros2 run tf2_shm_ros tf2_shm_listener --ros-args \
  -p common.shm_namespace:=async_bench -p common.tf_topic:=/async_bench/tf
```

In another terminal, pass the backend, namespace, number of pending requests, links, bursts, and delay in milliseconds. Use a fresh listener for each shared invocation so its history starts empty.

```bash
ros2 run tf2_shm_benchmarks tf2_shm_async shared async_bench 128 8 100 10
ros2 run tf2_shm_benchmarks python_async.py shared async_bench 128 8 100 10
```

Use `standard` in place of `shared` for the local TF2 run, with the separate listener stopped.
