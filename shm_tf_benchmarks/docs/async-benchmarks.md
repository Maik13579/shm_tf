# Deferred transform benchmarks

These benchmarks measure how quickly callbacks run after a publisher sends the transform they need. They compare stock TF2 with `shm_tf`, which shares one worker across requests on the same backend.

## Results

Each process registered a burst of pending requests, waited 10 ms and published the update. Each request used a distinct timestamp, so requests on the same link still needed separate interpolation. Each run repeated the burst 100 times. Callback latency starts at publication. Throughput includes the 10 ms delay between bursts.

The tables show medians across runs. For `shm_tf`, we ran the 128-request, eight-link workload 12 times in each language and the 128-request, one-link workload 12 times in C++. All other cases, including each stock TF2 workload, ran three times.

### 128 requests across eight links

| API    | Buffer    |     p50 |     p99 | CPU time | Callbacks/s | Threads | Peak RSS |
| ------ | --------- | ------: | ------: | -------: | ----------: | ------: | -------: |
| C++    | Stock TF2 | 0.86 ms | 1.60 ms |  0.345 s |      10,270 |      13 | 19.2 MiB |
| C++    | `shm_tf`  | 1.31 ms | 2.31 ms |  0.306 s |      10,415 |      14 | 19.6 MiB |
| Python | Stock TF2 | 2.82 ms | 7.70 ms |  0.641 s |       7,782 |      13 | 62.3 MiB |
| Python | `shm_tf`  | 3.39 ms | 6.41 ms |  0.761 s |       7,540 |      15 | 63.3 MiB |

CPU time covers all 100 bursts, including request registration and completion. Thread count during a wait and peak RSS refer to the benchmark process, which includes the publisher and executor. The shared-memory listener ran separately.

### p99 callback latency by workload

| API    | Requests | Links | Stock TF2 | `shm_tf` |
| ------ | -------: | ----: | --------: | -------: |
| C++    |        1 |     1 |   0.37 ms |  1.10 ms |
| C++    |       32 |     1 |   0.63 ms |  1.20 ms |
| C++    |      128 |     1 |   1.12 ms |  2.20 ms |
| C++    |       32 |     8 |   0.80 ms |  1.33 ms |
| C++    |      128 |     8 |   1.60 ms |  2.31 ms |
| Python |        1 |     1 |   0.77 ms |  1.49 ms |
| Python |       32 |     1 |   1.93 ms |  2.60 ms |
| Python |      128 |     1 |   4.88 ms |  6.32 ms |
| Python |       32 |     8 |   2.58 ms |  2.78 ms |
| Python |      128 |     8 |   7.70 ms |  6.41 ms |

The runs used an Intel Core i5-12500H with Linux 6.8.0-155, ROS 2 Jazzy, Cyclone DDS on loopback, GCC 13 in Release mode and Python 3.12.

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
