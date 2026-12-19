# Sharing a transform across PCs with DDS or the relay

Use this benchmark to compare two ways to get a direct writer's transform
to the other PCs on one robot. It measures the time spent in the broadcaster
and the time until a reader on each simulated PC sees the sample.

## Run locally

Build and source the ROS workspace. The runner starts and stops its own
listeners and relays. It uses unique TF topics and shared-memory namespaces.

```bash
ros2 run shm_tf_benchmarks delivery_bench.py --hosts 4 --hz 100 --seconds 5
```

The defaults are two hosts, 100 Hz and five seconds per transport. Choose
two to four hosts. Use `--first relay` to reverse the run order.
Redirect stdout to save the CSV. Process logs go to stderr.

## What changes between runs

One C++ node sends one dynamic `odom → base` transform per call. Each simulated
PC has its own `shm_tf_listener` process and a 4,096-sample ring. Both paths
use the same `shm_tf_ros::TransformBroadcaster` and write the source ring first.

- **DDS** uses `shm_then_tf`. The broadcaster publishes the transform on an
  isolated TF topic with the normal dynamic TF QoS. The remote listeners
  receive the message and write their local rings. The source listener
  ignores the reserved child.
- **Relay** uses `shm_only`. A separate [relay](../../shm_tf_relay/README.md)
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

| Hosts |   Hz | Send p50 (µs) | Remote p50 (µs) | Remote p99 (µs) | Total CPU (% of one core) | CPU saved |
| ----: | ---: | ------------: | --------------: | --------------: | ------------------------: | --------: |
|     2 |   50 |  158.7 / 22.0 |       464 / 428 |       729 / 714 |               3.29 / 1.74 |       47% |
|     2 |  100 |  135.0 / 20.7 |       445 / 353 |       702 / 626 |               5.89 / 3.00 |       49% |
|     2 |  500 |   53.7 / 10.6 |       267 / 246 |       540 / 580 |              15.71 / 9.45 |       40% |
|     2 | 1000 |    39.6 / 5.8 |       198 / 168 |       427 / 487 |             22.79 / 11.47 |       50% |
|     4 |   50 |  172.9 / 22.7 |       480 / 454 |       729 / 726 |               5.43 / 2.79 |       48% |
|     4 |  100 |  157.0 / 19.9 |       457 / 396 |       714 / 646 |              10.14 / 4.80 |       53% |
|     4 |  500 |    54.5 / 8.5 |       262 / 296 |       525 / 568 |             25.73 / 14.77 |       43% |
|     4 | 1000 |    48.0 / 8.5 |       167 / 159 |       382 / 416 |             37.76 / 21.02 |       44% |

Each transport delivered all 66,000 expected remote samples. Over 33,000
scheduled sends per transport, five DDS sends and one relay send started
at least one period late. The largest observed remote delays were 3.01 ms
with DDS and 2.65 ms with the relay.

At four hosts and 100 Hz, the relay cut the median broadcaster call from
157 µs to 20 µs. Remote p99 was 714 µs with DDS and 646 µs with the relay.
Measure on the target robot before choosing based on latency.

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
      ros2 run shm_tf_benchmarks delivery_bench.py \
        --first "$first" --hosts "$hosts" --hz "$hz" --seconds 5 \
        > "delivery_${first}_${hosts}_${hz}.csv" || exit 1
    done
  done
done
```
