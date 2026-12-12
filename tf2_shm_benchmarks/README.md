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
