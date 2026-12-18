# Deferred transform benchmarks

These benchmarks measure how quickly callbacks run after a publisher sends the transform they need. They compare stock TF2 with `shm_tf`, which shares one worker across requests on the same backend.

## Results

Each process registered a burst of pending requests, waited 10 ms, and published the update. Each request used a distinct timestamp, so requests on the same link still needed separate interpolation. Each run repeated the burst 100 times. The numbers are medians of three runs. Thread count and peak RSS are for the benchmark process, which includes the publisher and executor. The shared-memory listener ran separately. CPU time covers all 100 bursts, including request registration and completion.

### 128 requests across eight links

| API    | Buffer    | Threads during wait | p99 callback | CPU time   | Peak RSS     |
| ------ | --------- | ------------------: | -----------: | ---------: | -----------: |
| C++    | Stock TF2 |              **13** |  **2.15 ms** |     0.42 s | **18.9 MiB** |
| C++    | `shm_tf`  |                  14 |      2.49 ms | **0.35 s** |     19.0 MiB |
| Python | Stock TF2 |              **13** |  **4.90 ms** | **0.57 s** | **61.4 MiB** |
| Python | `shm_tf`  |                  15 |      6.73 ms |     0.88 s |     62.5 MiB |

### p99 callback latency by workload

| API    | Requests | Links | Stock TF2   |      `shm_tf` |
| ------ | -------: | ----: | ----------: | ------------: |
| C++    |        1 |     1 | **0.53 ms** |       1.11 ms |
| C++    |       32 |     1 | **0.69 ms** |       1.41 ms |
| C++    |      128 |     1 | **1.37 ms** |       2.62 ms |
| C++    |       32 |     8 | **0.95 ms** |       1.38 ms |
| C++    |      128 |     8 | **2.15 ms** |       2.49 ms |
| Python |        1 |     1 | **0.84 ms** |       1.49 ms |
| Python |       32 |     1 | **1.74 ms** |       3.06 ms |
| Python |      128 |     1 | **4.33 ms** |       7.55 ms |
| Python |       32 |     8 | **2.43 ms** |       2.84 ms |
| Python |      128 |     8 | **4.90 ms** |       6.73 ms |

With 128 requests across eight links, `shm_tf` completed about 10,240 callbacks/s in C++ and 7,120 callbacks/s in Python. Throughput includes the 10 ms delay between bursts.

The runs used an Intel Core i5-12500H with Linux 6.8.0-155, ROS 2 Jazzy, Cyclone DDS, GCC 13 in Release mode and Python 3.12.

## Reproduce the workload

Use an isolated ROS domain. For a shared run, start a separate listener in the benchmark namespace.

```bash
ros2 run shm_tf_ros shm_tf_listener --ros-args \
  -p common.shm_namespace:=async_bench -p common.tf_topic:=/async_bench/tf
```

In another terminal, pass the backend, namespace, number of pending requests, links, bursts, and delay in milliseconds. Use a fresh listener for each shared invocation so its history starts empty.

```bash
ros2 run shm_tf_benchmarks shm_tf_async shared async_bench 128 8 100 10
ros2 run shm_tf_benchmarks python_async.py shared async_bench 128 8 100 10
```

Use `standard` in place of `shared` for the local TF2 run, with the separate listener stopped.
