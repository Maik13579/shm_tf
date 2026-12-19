# Benchmark results

## What the results show

- **Many local clients.** With 32 C++ clients on one ROS 2 Jazzy host, `shm_tf` and standard TF2 each served 3,200 latest lookups/s. Total memory was **89.4 MiB PSS** for `shm_tf` and **224.7 MiB PSS** for standard TF2. CPU use was **0.174** and **0.773 cores**, respectively.
- **A few clients.** Standard TF2 used less memory with one or two clients because the shared-memory listener adds a fixed cost.
- **Deep histories and waiting.** Shared memory was much faster for random lookups in the 65,536-sample history and woke blocked readers sooner after new data arrived.
- **One buffer for many nodes.** The TF2 action server is the closest design to `shm_tf`. Both serve one history to many clients. The action server can serve clients on other hosts, with a ROS round trip for each lookup.

## ROS client scaling

Each client requested 100 latest lookups/s for four seconds. The eight-edge chain had six dynamic links publishing at 100 Hz and two static links. Shared-memory rings held 128 samples per dynamic link, and standard TF2 used a matching 1.27-second cache. Each latency below is the median across the individual client medians.

| Clients | Shared memory | Standard TF2 | TF2 action server |
| ------: | ------------: | -----------: | ----------------: |
|       1 |      14.98 µs |     20.06 µs |           1.02 ms |
|       2 |      15.31 µs |     13.97 µs |         973.13 µs |
|       4 |      15.04 µs |     13.05 µs |         908.19 µs |
|       8 |      10.91 µs |     11.67 µs |           1.26 ms |
|      16 |      10.34 µs |     11.15 µs |          14.72 ms |
|      32 |       9.63 µs |     10.73 µs |          30.82 ms |

Both local buffers met the requested rate with zero errors at every client count. The action server began missing scheduled requests at eight clients. At 32 clients, it completed 465 lookups/s, missed 10,886 scheduled slots and failed 54 requests. The median client p99 was 25.80 µs for shared memory, 28.10 µs for standard TF2 and 2.00 s for the action server. Latency includes attempts that failed.

### CPU and memory

Values include the publisher, clients, and any separate listener or server. CPU is expressed in fully occupied logical cores. Proportional set size (PSS) divides the cost of shared pages, such as code in loaded libraries, among the processes that use them. The table shows total PSS.

| Clients | Shared memory | Standard TF2 | TF2 action server |
| ------: | ------------: | -----------: | ----------------: |
|       1 |      24.3 MiB |     18.8 MiB |          24.0 MiB |
|       2 |      26.6 MiB |     23.1 MiB |          28.8 MiB |
|       4 |      31.2 MiB |     31.9 MiB |          45.5 MiB |
|       8 |      39.9 MiB |     51.0 MiB |          75.4 MiB |
|      16 |      56.4 MiB |     97.2 MiB |         149.4 MiB |
|      32 |      89.4 MiB |    224.7 MiB |         320.5 MiB |

At 32 clients, shared memory used 0.174 CPU cores, standard TF2 used 0.773 and the action server used 8.555. With one client, the corresponding values were 0.044, 0.043 and 0.142 cores.

In a separate two-client run, median two-time lookups were 22.1–22.6 µs with shared memory, 29.4–30.9 µs with standard TF2 and 895.3–911.4 µs with the action server. Each client issued 100 lookups/s against the same eight-edge workload.

With four C++ processes making 250 latest lookups/s each, median latency went from 9.55 µs on `fdf289e` to 9.74 µs, and p99 went from 29.09 to 30.39 µs. Each figure is the median across clients and then across eight three-second runs. The builds alternated order and each had lower median latency in four pairs. These synchronous requests bypass the async waiter.

## Fixed-client rate sweep

Eight independent C++ clients requested latest transforms from the same eight-edge chain at each rate. The publisher ran at 100 Hz. Shared-memory rings held 1,024 samples, and TF2 used the equivalent history duration. Each backend ran separately for five seconds per rate on the x86-64 host described below, using ROS 2 Jazzy and Cyclone DDS. Clients staggered their requests and skipped expired slots. The latency column is the highest p99 among the eight clients and measures lookup call time. CPU includes the publisher, clients, and any separate listener or server, measured during the middle of the window.

| Offered lookups/s | Shared memory | Standard TF2 | TF2 action server |
| ----------------: | ------------: | -----------: | ----------------: |
|                80 |            80 |           80 |                80 |
|               200 |           200 |          200 |               200 |
|               800 |           800 |          800 |             673.6 |
|             8,000 |         8,000 |        8,000 |             768.8 |
|            40,000 |      39,986.4 |     39,978.6 |             761.6 |
|           160,000 |      87,177.8 |     85,398.6 |             743.4 |

The table below shows CPU, tail latency, missed slots and failed requests at three rates from the sweep.

| Offered lookups/s | Backend           | Worst client p99 | CPU cores | Missed slots | Failed |
| ----------------: | ----------------- | ---------------: | --------: | -----------: | -----: |
|               200 | Shared memory     |        142.13 µs |     0.061 |            0 |      0 |
|               200 | Standard TF2      |         49.10 µs |     0.179 |            0 |      0 |
|               200 | TF2 action server |          2.34 ms |     0.766 |            0 |      0 |
|            40,000 | Shared memory     |          7.30 µs |     0.218 |           68 |      0 |
|            40,000 | Standard TF2      |          7.39 µs |     0.336 |          107 |      0 |
|            40,000 | TF2 action server |         30.49 ms |     4.638 |      196,192 |      0 |
|           160,000 | Shared memory     |          4.99 µs |     0.388 |      364,111 |      0 |
|           160,000 | Standard TF2      |          6.17 µs |     0.500 |      373,007 |      0 |
|           160,000 | TF2 action server |         31.38 ms |     4.286 |      796,283 |      0 |

Every attempted lookup succeeded in this sweep. At 40,000 offered lookups/s, shared memory used 35% less CPU than standard TF2. With a budget of 5 ms at p99 and at least 99% of offered requests completed, the highest tested rate that qualified was 40,000 lookups/s for shared memory, 40,000 for standard TF2 and 200 for the action server. Missed slots include time spent waiting for OS scheduling or for an earlier call.

## Graph updates

When a detector publishes a new frame, the next reader imports the graph change. The table shows how long it takes to resolve each new frame as the graph grows.

| Frames added |     p50 |      p99 |
| -----------: | ------: | -------: |
|          100 | 2.32 µs |  4.63 µs |
|        1,000 | 2.90 µs | 13.62 µs |

The `refresh_new_frame` case starts with a root and one child. Each iteration adds one static child, then times `getFrameId()` for that child. The timer excludes insertion. Each row summarizes a growing graph. The reader still copies the frame-ID index and block references on each refresh.

```bash
taskset -c 2,4 ros2 run shm_tf_benchmarks shm_tf_contention registry 100
taskset -c 2,4 ros2 run shm_tf_benchmarks shm_tf_contention registry 1000
```

Each value is the median of three runs on logical CPUs 2 and 4. All timed new-frame resolutions succeeded. In the 1,000-round case, median registry attachment took 7.99 µs and the first lookup with lazy mapping took 10.69 µs.

In a separate case, a reader looked up an existing transform 10,000 times while another thread added 1,000 frames. Across three runs, median latency was 119 ns and p99 was 7.69 µs. All 30,000 attempts succeeded. In eight additional paired runs, 3 of 80,000 lookups failed on this build and 2 of 80,000 failed on `fdf289e`. The benchmark counts failures without recording their status. A reader can return `Status::busy` if the graph changes through all eight retries.

## Local history, waiting, and batches

The lookup rows show median latency across three runs of 3,000 queries per case on logical CPU 6. The `shm_tf` reader used frame handles.

| One-edge lookup   | Samples retained | `shm_tf` | TF2 BufferCore |
| ----------------- | ---------------: | -------: | -------------: |
| Latest            |            1,024 |    54 ns |         108 ns |
| Recent historical |            1,024 |    74 ns |         113 ns |
| Random historical |            1,024 |   127 ns |         722 ns |
| Random historical |           65,536 |   396 ns |       71.07 µs |

The two wait rows show medians across three runs of `shm_tf_contention wait 4 20`. Waiting includes thread scheduling and wake-up time.

| Workload                                                                     |                Shared memory |                               Standard TF2 |
| ---------------------------------------------------------------------------- | ---------------------------: | -----------------------------------------: |
| Four readers waiting for two edges, median time from insertion to completion |                     69.83 µs |                                    8.01 ms |
| Expiration of a 20 ms wait, median                                           |                     20.07 ms |                                   20.40 ms |
| Deskew 100,000 sorted points across eight edges, median                      | 25.17 ms in one native batch | 445.98 ms with individual two-time queries |

The deskew rerun used rings of 1,024 samples. Both paths wrote transformed points to preallocated arrays. All points were checked against `tf2::BufferCore` after timing.

## Python

For lookups returning the same ROS message type, median latest latency was 9.10 µs for shared memory, 9.86 µs for standard Python TF2 and 7.74 ms for the Python action client. [Python measurements and methodology](python-benchmarks.md)

In a separate Python deskew benchmark, 100,000 sorted points took 25.08 ms in one native batch and 1.37 s in a Python loop issuing individual TF2 lookups.

## Benchmark conditions

The runs used an Intel Core i5-12500H, Linux 6.8.0-155-generic, ROS 2 Jazzy, Cyclone DDS, GCC 13.3.0 with `-O3 -DNDEBUG`, and Python 3.12.3. The ROS scaling rerun allowed participant indices through 64 on loopback so all 32 action and standard clients could start. Resource samples for the scaling results covered 0.8 to 3.2 seconds into the four-second measurement window. These are short, single-host measurements.

[Benchmark tools](../README.md) · [Python benchmark methodology](python-benchmarks.md)

## Sharing a backend within one process

`use_shared_backend` defaults to `true`. Buffers with matching settings in the same process reuse their local frame graph, mappings, and cached paths. In an earlier measurement with 32 buffers and 500 frames, sharing reduced local cache heap from **7.35 MiB to 238 KiB**.

Each backend distributes snapshot reference counts across 16 reader slots. Threads that land on the same slot briefly share a lock when acquiring the snapshot. All slots share the same graph and mappings. A topology change invalidates the slots. Ordinary updates to an existing ring leave them intact.

Eight threads sharing a backend reached **97.5 million lookups/s** in this run. Each thread ran on a separate physical core and repeatedly queried one prepared frame pair over a single dynamic edge with the writer idle. This is the median of eight 100 ms Release runs. In a separate test with eight readers, the median first lookup after reparenting took **2.60 µs**.

An earlier comparison of the reader slots against `4e6bb94` measured a throughput increase from 4.1 to 100.2 million lookups/s and a rise in first lookup latency after reparenting from 1.72 to 2.56 µs. Separate client processes already have independent backends.
