# Sharing a transform across PCs with DDS or the relay

Use this benchmark to compare two ways to get a direct writer's transform
to the other PCs on one robot. It measures the time spent in the broadcaster
and the time until a reader on each simulated PC sees the sample.

## Run locally

Build and source the ROS workspace. The runner starts and stops its own
listeners and relays. It uses unique TF topics and shared-memory namespaces.

```bash
ros2 run tf2_shm_benchmarks delivery_bench.py --hosts 4 --hz 100 --seconds 5
```

The defaults are two hosts, 100 Hz and five seconds per transport. Choose
two to four hosts. Use `--first relay` to reverse the run order.
Redirect stdout to save the CSV. Process logs go to stderr.

## What changes between runs

One C++ node sends one dynamic `odom → base` transform per call. Each simulated
PC has its own `tf2_shm_listener` process and a 4,096-sample ring. Both paths
use the same `tf2_shm_ros::TransformBroadcaster` and write the source ring first.

- **DDS** uses `shm_then_tf`. The broadcaster publishes the transform on an
  isolated TF topic with the normal dynamic TF QoS. The remote listeners
  receive the message and write their local rings. The source listener
  ignores the reserved child.
- **Relay** uses `shm_only`. A separate [relay](../../tf2_shm_relay/README.md)
  on each host forwards or imports the fixed-parent transform over TCP.
  The listeners own the rings and continue running.

The benchmark waits for a warm-up transform to reach every graph. One reader
thread per graph then waits on its ring and reads each retained sequence.
The transform stamp carries the machine's monotonic time and the X translation
carries a sequence number. Missing samples cause a nonzero exit status.

## Reading the CSV

- Host 0 is the local reader. Other rows show delivery to each remote reader.
  Latency starts immediately before stamping the transform and ends when the
  reader reads the sample. This includes scheduling, transport and ring access.
- `send_p50_us` and `send_p99_us` measure the caller's time through
  `sendTransform()`. The relay does its network work in a separate process,
  so a shorter call need not mean earlier delivery.
- `late` counts sends that started at least one period behind schedule.
  `missed` counts samples a reader did not see, allowing one second to drain.
- CPU is measured over the publishing window as a percentage of one core.
  `listener_cpu_pct` and `relay_cpu_pct` are per host. `worker_cpu_pct` covers
  the broadcaster and all reader threads. `total_cpu_pct` sums that worker,
  all listeners and all relays. The runner is excluded. The send timings,
  worker CPU and total CPU repeat on each host row.

## Loopback results

Intel Core i5-12500H, ROS 2 Jazzy, Release build. Cyclone DDS used loopback
with multicast disabled. TCP used a different loopback address per host.
All processes shared the same kernel and monotonic clock. A real network,
different middleware settings and host scheduling can change these results.

Each pair is **DDS / relay**. Each setting ran twice for five seconds per
transport, once in each order. The table averages each run's reported
percentiles across remote readers and both runs. CPU savings use the two
mean total CPU values.

| Hosts | Hz | Send p50 (µs) | Remote p50 (µs) | Remote p99 (µs) | Total CPU (% of one core) | CPU saved |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 2 | 50 | 109.7 / 18.6 | 421 / 343 | 703 / 604 | 2.82 / 1.57 | 44% |
| 2 | 100 | 115.2 / 15.3 | 363 / 356 | 686 / 627 | 5.31 / 2.79 | 48% |
| 2 | 500 | 63.3 / 8.3 | 267 / 253 | 561 / 497 | 17.54 / 8.78 | 50% |
| 2 | 1000 | 31.0 / 6.4 | 138 / 141 | 365 / 453 | 19.32 / 12.16 | 37% |
| 4 | 50 | 140.2 / 17.0 | 420 / 385 | 724 / 633 | 4.89 / 2.37 | 52% |
| 4 | 100 | 121.8 / 19.1 | 389 / 406 | 689 / 692 | 9.14 / 4.89 | 47% |
| 4 | 500 | 61.9 / 9.4 | 256 / 282 | 522 / 568 | 28.65 / 15.26 | 47% |
| 4 | 1000 | 41.3 / 8.8 | 144 / 182 | 382 / 406 | 36.41 / 21.95 | 40% |

Each transport delivered all 66,000 expected remote samples. Over 33,000
scheduled sends per transport, seven DDS sends and one relay send started
at least one period late. The largest observed remote delays were 3.88 ms
with DDS and 1.60 ms with the relay.

The relay consistently reduced CPU use and time in the broadcaster. Remote
delivery depended on the workload. At four hosts and 100 Hz, the relay cut
the median call from 122 µs to 19 µs while remote p99 stayed near 690 µs
for both paths. At four hosts and 1,000 Hz, DDS reached readers 38 µs sooner
at the median. Measure on the target robot before choosing based on latency.

## Reproduce the comparison

Use an otherwise idle machine with Cyclone DDS installed. Keep the runner
on a dedicated ROS domain. The following settings restrict DDS to loopback.

```bash
export ROS_DOMAIN_ID=176
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General></Domain></CycloneDDS>'

for first in dds relay; do
  for hosts in 2 4; do
    for hz in 50 100 500 1000; do
      ros2 run tf2_shm_benchmarks delivery_bench.py \
        --first "$first" --hosts "$hosts" --hz "$hz" --seconds 5 \
        > "delivery_${first}_${hosts}_${hz}.csv" || exit 1
    done
  done
done
```
