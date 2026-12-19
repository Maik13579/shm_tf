# Benchmark results

## What the results show

- **Many local clients.** At 32 clients, `shm_tf` and standard TF2 both handled 3,200 latest lookups/s. Total system memory was **87 MiB PSS** for `shm_tf` and **223 MiB PSS** for standard TF2. Total CPU use was **0.11** and **0.72 cores**, respectively.
- **A few clients.** Standard TF2 used less total memory with one or two clients and had lower median latest-lookup latency through four clients in the ROS scaling run. A separate shared-memory listener adds a fixed cost.
- **Deep histories and waiting.** Shared memory was much faster for random lookups in the 65,536-sample history and woke blocked readers sooner after new data arrived.
- **One buffer for many nodes.** The TF2 action server is the closest design to `shm_tf`. Both serve one history to many clients. The action server can serve clients on other hosts, with a ROS round trip for each lookup.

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

## Graph updates

When a detector publishes a new frame, the next reader imports the graph change. The table shows how long it takes to resolve each new frame as the graph grows.

| Frames added |     p50 |     p99 |
| -----------: | ------: | ------: |
|          100 | 2.13 µs | 3.97 µs |
|        1,000 | 2.38 µs | 5.42 µs |

The `refresh_new_frame` case starts with a root and one child. Each iteration adds one static child, then times `getFrameId()` for that child. The timer excludes insertion. Each row summarizes a growing graph. The reader still copies the frame-ID index and block references on each refresh.

```bash
taskset -c 2,4 ros2 run shm_tf_benchmarks shm_tf_contention registry 100
taskset -c 2,4 ros2 run shm_tf_benchmarks shm_tf_contention registry 1000
```

Each value is the median of five runs on logical CPUs 2 and 4. All timed new-frame resolutions succeeded. In the 1,000-round run, the median time to attach to the initial registry was 6.91 µs and the first lookup with lazy mapping took 9.39 µs.

In a separate case, a reader looked up an existing transform 10,000 times while another thread added 1,000 frames. Across five runs, median latency was 173 ns and p99 was 3.92 µs. These figures include four failed attempts out of 50,000. A diagnostic run reproduced `Status::busy` when the graph kept changing through all eight retries.

## Local history, waiting, and batches

The lookup rows show median latency across five runs of 2,000 queries per case on logical CPU 4. The `shm_tf` reader used frame handles.

| One-edge lookup   | Samples retained |   `shm_tf` | TF2 BufferCore |
| ----------------- | ---------------: | ---------: | -------------: |
| Latest            |            1,024 |  **93 ns** |         117 ns |
| Recent historical |            1,024 |     122 ns |     **112 ns** |
| Random historical |            1,024 | **184 ns** |        1.52 µs |
| Random historical |           65,536 | **361 ns** |        59.7 µs |

The two wait rows show medians across three runs of `shm_tf_contention wait 4 20`. Waiting includes thread scheduling and wake-up time.

| Workload                                                                     |                   Shared memory |                            Standard TF2 |
| ---------------------------------------------------------------------------- | ------------------------------: | --------------------------------------: |
| Four readers waiting for two edges, median time from insertion to completion |                     **54.3 µs** |                                 7.97 ms |
| Expiration of a 20 ms wait, median                                           |                    **20.09 ms** |                                20.40 ms |
| Deskew 100,000 sorted points across eight edges, median                      | **36.4 ms** in one native batch | 608 ms with individual two-time queries |

The deskew rerun used rings of 1,024 samples. Both paths wrote transformed points to preallocated arrays. All points were checked against `tf2::BufferCore` after timing.

## Python

For lookups returning the same ROS message type, median latest latency was 10.5 µs for shared memory, 27.6 µs for standard Python TF2, and 9.57 ms for the Python action client. At four caller threads, shared memory had the lowest median and standard Python TF2 had a lower p99 than shared memory. [Python measurements and methodology](python-benchmarks.md)

In a separate Python deskew benchmark, 100,000 sorted points took 35.7 ms in one native batch and 1.56 s in a Python loop issuing individual TF2 lookups.

## Benchmark conditions

The runs used an Intel Core i5-12500H, Linux 6.8.0-155-generic, ROS 2 Jazzy, Cyclone DDS, GCC 13.3.0 with `-O3 -DNDEBUG`, and Python 3.12.3. The ROS scaling rerun used 64 participant indices on loopback so all 32 action and standard clients could start. Resource samples for the scaling results covered 1.5 to 3.8 seconds after starting the clients. These are short, single-host measurements.

[Benchmark tools](../README.md) · [Python benchmark methodology](python-benchmarks.md)

## Sharing a backend within one process

`use_shared_backend` defaults to `true`. Buffers with matching settings in the same process reuse their local frame graph, mappings, and cached paths. With 32 buffers and 500 frames, sharing reduced local cache heap from **7.35 MiB to 238 KiB**.

Each backend distributes snapshot reference counts across 16 reader slots. Threads that land on the same slot briefly share a lock when acquiring the snapshot. All slots share the same graph and mappings. A topology change invalidates the slots. Ordinary updates to an existing ring leave them intact.

On an Intel Core i5-12500H, eight threads sharing a backend reached **100.2 million lookups/s**, up from **4.1 million** before this change. Each thread ran on a separate physical core and repeatedly queried one prepared frame pair over a single dynamic edge with the writer idle. These are medians of eight 100 ms Release runs. In a separate test with eight readers, the median first lookup after reparenting rose from **1.72 µs to 2.56 µs**. Separate client processes already have independent backends.
