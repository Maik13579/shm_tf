# Benchmark results

## What the results show

- **Many local clients.** At 32 clients, `tf2_shm` and standard TF2 both handled 3,200 latest lookups/s. Total system memory was **87 MiB PSS** for `tf2_shm` and **223 MiB PSS** for standard TF2. Total CPU use was **0.11** and **0.72 cores**, respectively.
- **A few clients.** Standard TF2 used less total memory with one or two clients and had lower median latest-lookup latency through four clients in the ROS scaling run. A separate shared-memory listener adds a fixed cost.
- **Deep histories and waiting.** Shared memory was much faster for random lookups in the 65,536-sample history and woke blocked readers sooner after new data arrived.
- **One buffer for many nodes.** The TF2 action server is the closest design to `tf2_shm`. Both serve one history to many clients. The action server can serve clients on other hosts, with a ROS round trip for each lookup.

## ROS client scaling

Each client requested 100 latest lookups/s for four seconds. The eight-edge chain had six dynamic links publishing at 100 Hz and two static links. Shared-memory rings held 128 samples per dynamic link, and standard TF2 used a matching 1.27-second cache. Each latency below is the median across the individual client medians.

| Clients | Shared-memory latest lookup | Standard TF2 latest lookup | TF2 action latest lookup |
| ------: | --------------------------: | -------------------------: | -----------------------: |
|       1 |                     17.0 µs |                **15.5 µs** |                  0.66 ms |
|       2 |                     14.2 µs |                **12.4 µs** |                  0.72 ms |
|       4 |                     14.3 µs |                 **8.6 µs** |                   3.2 ms |
|       8 |                 **10.6 µs** |                    12.1 µs |                   7.6 ms |
|      16 |                 **10.1 µs** |                    11.7 µs |                  15.3 ms |
|      32 |                 **10.3 µs** |                    10.5 µs |                  30.1 ms |

Standard TF2 and shared memory met the requested rate and had zero lookup errors at every count. The action server fell below the offered rate at eight clients. At 32 clients it completed 434 successful lookups/s and failed 50 of 2,087 attempted requests. At that count the median client p99 was 28.3 µs for shared memory, 31.5 µs for standard TF2, and 1.43 s for the action server. Latency includes attempts that failed.

### CPU and memory

Values include the publisher, clients, and any separate listener or server. CPU is expressed in fully occupied logical cores. Proportional set size (PSS) divides the cost of shared pages, such as code in loaded libraries, among the processes that use them. In the 32-client standard TF2 run, a typical client accounted for about 6.8 MiB of PSS and the publisher accounted for about 6.7 MiB. This workload used a small TF graph and a short history, so the totals are specific to this benchmark.

| Clients | Shared-memory PSS | Standard TF2 PSS | TF2 action PSS |
| ------: | ----------------: | ---------------: | -------------: |
|       1 |          21.7 MiB |     **16.9 MiB** |       22.3 MiB |
|       2 |          24.2 MiB |     **21.6 MiB** |       27.4 MiB |
|       4 |      **29.0 MiB** |         30.6 MiB |       44.6 MiB |
|       8 |      **37.6 MiB** |         50.0 MiB |       74.1 MiB |
|      16 |      **54.3 MiB** |         96.2 MiB |      150.3 MiB |
|      32 |      **86.8 MiB** |        222.8 MiB |      324.1 MiB |

At 32 clients, shared memory used 0.11 CPU cores, standard TF2 used 0.72, and the action server used 8.20. With one client, the standard and shared-memory systems both used about 0.04 CPU cores.

In a separate two-client run, median two-time lookups were 16.2–16.8 µs with shared memory, 15.5–15.7 µs with standard TF2, and 623–627 µs with the action server. Each client issued 100 lookups/s against the same eight-edge workload. All lookups succeeded.

## Fixed-client rate sweep

Eight independent C++ clients requested latest transforms from the same eight-edge chain at each rate. The publisher ran at 100 Hz. Shared-memory rings held 1,024 samples, and TF2 used the equivalent history duration. Each backend ran separately for five seconds per rate on the x86-64 host described below, using ROS 2 Jazzy and Cyclone DDS. Clients staggered their requests and skipped expired slots. The latency column is the highest p99 among the eight clients and measures lookup call time. CPU includes the publisher, clients, and any separate listener or server, measured during the middle of the window.

| Offered lookups/s | Shared memory | Standard TF2 | TF2 action server |
| ----------------: | ------------: | -----------: | ----------------: |
|                80 |        **80** |       **80** |            **80** |
|               200 |       **200** |      **200** |           **200** |
|               800 |       **800** |      **800** |             647.8 |
|             8,000 |     **8,000** |      7,999.8 |               607 |
|            40,000 |  **39,984.6** |     39,967.8 |             703.2 |
|           160,000 |      90,089.2 | **90,254.6** |             666.2 |

The table below shows CPU, tail latency, and missed slots at three rates from the sweep.

| Offered lookups/s | Backend           | Worst client p99 | CPU cores | Missed slots |
| ----------------: | ----------------- | ---------------: | --------: | -----------: |
|               200 | Shared memory     |         40.12 µs | **0.028** |        **0** |
|               200 | Standard TF2      |     **36.99 µs** |     0.110 |        **0** |
|               200 | TF2 action server |          1.84 ms |     0.652 |        **0** |
|            40,000 | Shared memory     |      **6.41 µs** | **0.253** |       **77** |
|            40,000 | Standard TF2      |          6.44 µs |     0.375 |          161 |
|            40,000 | TF2 action server |         38.25 ms |     4.465 |      196,484 |
|           160,000 | Shared memory     |      **5.30 µs** | **0.475** |      349,554 |
|           160,000 | Standard TF2      |          5.87 µs |     0.596 |  **348,727** |
|           160,000 | TF2 action server |         38.63 ms |     4.002 |      796,669 |

With a budget of 5 ms at p99 and at least 99% of offered requests completed, the highest tested rate that qualified was 40,000 lookups/s for both local buffers and 200 lookups/s for the action server. At 40,000 offered lookups/s, shared memory used about 32% less CPU than standard TF2. At 160,000 offered lookups/s, both local buffers completed about 90,000 lookups/s, with many expired slots. Missed slots include time spent waiting for OS scheduling or for an earlier call. Every attempted lookup succeeded in this run.

## Local history, waiting, and batches

These native measurements compare the production shared-memory buffer with TF2 on the same host. The lookup microbenchmark used 2,000 queries per case and histories from 128 to 65,536 samples.

| One-edge lookup   | Samples retained | Shared memory with handles | Standard TF2 BufferCore |
| ----------------- | ---------------: | -------------------------: | ----------------------: |
| Latest            |            1,024 |                 **114 ns** |                  134 ns |
| Recent historical |            1,024 |                 **131 ns** |                  139 ns |
| Random historical |            1,024 |                 **225 ns** |                  834 ns |
| Random historical |           65,536 |                 **677 ns** |                  101 µs |

| Workload                                                                     |                   Shared memory |                            Standard TF2 |
| ---------------------------------------------------------------------------- | ------------------------------: | --------------------------------------: |
| Four readers waiting for two edges, median time from insertion to completion |                     **19.7 µs** |                                 8.01 ms |
| Expiration of a 20 ms wait, median                                           |                    **20.03 ms** |                                20.25 ms |
| Deskew 100,000 sorted points across eight edges, median                      | **36.4 ms** in one native batch | 608 ms with individual two-time queries |

The deskew rerun used rings of 1,024 samples. Both paths wrote transformed points to preallocated arrays. All points were checked against `tf2::BufferCore` after timing. In separate startup measurements, attaching to the registry took 23.2 µs at the median. The first lookup with lazy mapping took 32.2 µs.

## Python

For lookups returning the same ROS message type, median latest latency was 10.5 µs for shared memory, 27.6 µs for standard Python TF2, and 9.57 ms for the Python action client. At four caller threads, shared memory had the lowest median and standard Python TF2 had a lower p99 than shared memory. [Python measurements and methodology](python-benchmarks.md)

In a separate Python deskew benchmark, 100,000 sorted points took 35.7 ms in one native batch and 1.56 s in a Python loop issuing individual TF2 lookups.

## Benchmark conditions

The runs used an Intel Core i5-12500H, Linux 6.8.0-155-generic, ROS 2 Jazzy, Cyclone DDS, GCC 13.3.0 with `-O3 -DNDEBUG`, and Python 3.12.3. The ROS scaling rerun used 64 participant indices on loopback so all 32 action and standard clients could start. Resource samples for the scaling results covered 1.5 to 3.8 seconds after starting the clients. These are short, single-host measurements.

## Additional benchmark runs

### C++ client scaling and history

In a four-second test, 32 C++ client processes each requested 100 latest transforms per second. The test graph had six dynamic links publishing at 100 Hz and two static links. The configured history was about 1.27 seconds per dynamic link.

| Metric               |      `tf2_shm` | Standard TF2 |
| -------------------- | -------------: | -----------: |
| Completed lookups/s  |      **3,200** |    **3,200** |
| Median latest lookup |     **8.6 µs** |      10.2 µs |
| Total CPU use        | **0.13 cores** |   0.63 cores |
| Total memory (PSS)   |     **88 MiB** |      223 MiB |

Memory includes the clients, publisher, and any separate listener. It is measured as proportional set size (PSS), which divides the cost of shared pages such as libraries among the processes that use them. With one or two clients in this test, standard TF2 used less total memory.

History size matters. In a separate single-link test with 65,536 samples, median random lookup took **592 ns** with a shared-memory frame handle and **74.8 µs** with `tf2::BufferCore`.

### Python client scaling and lookup latency

- **Latest `TransformStamped` lookup.** Median latency was **8.7 µs** with `tf2_shm`, **10.2 µs** with standard TF2, and **7.32 ms** through the TF2 action server.
- **Eight Python client processes.** Both local buffers completed 400 lookups/s. Total CPU use was **0.16 cores** with `tf2_shm` and **0.86 cores** with standard TF2.

[Benchmark tools](../README.md) · [Python benchmark methodology and earlier results](python-benchmarks.md)

### Sharing a backend within one process

`use_shared_backend` defaults to `true`. Buffers with matching settings in the same process reuse their local frame graph, mappings, and cached paths. With 32 buffers and 500 frames, sharing reduced local cache heap from **7.35 MiB to 238 KiB**.

With eight threads doing lookups as fast as possible on an Intel Core i5-12500H, peak throughput was **4.2 million lookups/s** with sharing and **32.5 million lookups/s** with private backends. At 8,000 lookups/s, both had about **6.7 µs p99**. If several buffers in one process need more than about 4 million lookups/s, try private backends with `options.use_shared_backend = false` in C++ or `Buffer(use_shared_backend=False)` in Python.
