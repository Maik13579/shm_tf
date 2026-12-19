# shm_tf_relay

The relay is designed for **one robot whose software runs across multiple PCs**.
It forwards live dynamic transforms between those PCs. Each PC keeps its own
shared-memory graph, so readers keep using the local buffer. The relay uses
the native C++ core and yaml-cpp and runs without ROS.

Configure fixed edges for known children or [dynamic exports](#dynamic-exports)
for new child IDs and changing parents. Unconfigured children stay local.
Each host provides its own static transforms.

**Use a separate relay mesh for each robot.** Each pair of PCs shares one
bidirectional TCP connection. Four PCs need 6 connections in total, while
50 PCs in a single mesh would need 1,225. Every PC also receives and stores
updates for every exported frame. That scales poorly across a fleet, where
each robot rarely needs the full TF history of every other robot.

A connection starts with **only the latest available sample of each exported
ring**. The relay then sends new samples with their original timestamps.
It never requests missed history or clears an imported ring.

**Using ROS 2?** The [distributed launch guide](../docs/distributed.md)
shows how to start the listener and relay from one shared robot configuration
and generate the ring reservations automatically.

## Example with three computers

A base controller on `control` writes `odom → base_link`. Localization on
`navigation` writes `map → odom`. The `perception` host needs both transforms
but produces neither. Copy the same [robot.yaml](config/robot.yaml) to all
three computers and set the addresses for your network.

```yaml
port: 18500
hosts:
  control:
    address: 192.168.1.10
    frames:
      base_link: odom
  navigation:
    address: 192.168.1.11
    frames:
      odom: map
  perception:
    address: 192.168.1.12
    frames: {}
```

Each entry under `frames` is **child: parent**. Each child has one owner.
All other hosts import that edge. Use distinct IPv4 addresses. A host may
also specify its local `shm_namespace`, `shm_prefix` and `domain_id`.
Defaults match the core, including `ROS_DOMAIN_ID` if set.

Alternatively, use the [extended configuration](../docs/distributed.md#configure-the-robot-once)
to distinguish local direct writers from ordinary graph inserts and to exclude
local-only rings from the network. The native relay accepts both formats.
Preview the required local graph settings without starting a relay.

```bash
shm_tf_relay --host perception --config robot.yaml --print-reservations
```

### Set up each local graph

Start a [standalone server](../shm_tf_server/README.md), a [native GraphWriter](../docs/native/cpp.md) or a
[listener](../docs/ros/listener-configuration.md) on each computer. The graph
owner must reserve each imported fixed edge for a direct writer at startup.
The relay claims those rings even while the remote peer is offline.

| Host | Reserve for the relay | Locally produced |
| --- | --- | --- |
| control | `odom: map` | `base_link: odom` |
| navigation | `base_link: odom` | `odom: map` |
| perception | `odom: map`, `base_link: odom` | None |

For example, on `perception` pass these options to the native graph owner.

```cpp
shm_tf::WriterOptions options;
options.direct_writers = {{"odom", "map"}, {"base_link", "odom"}};
shm_tf::GraphWriter graph(options);
```

With the server or ROS listener, put
the same mapping under `buffer.direct_writers`. The owner also needs reservations
for any local [direct writers](../docs/direct-writers.md). Ordinary local
graph inserts need no reservation. The relay can export either kind.

## Dynamic exports

Add this mapping under one host, such as `hosts.perception`, in the native
file. The [ROS launch example](../docs/distributed.md#relay-dynamically-discovered-children)
uses the same host settings under `relay.hosts`.

```yaml
transform_writers:
  camera:
    child_prefixes: ["tag_"]
    queue_capacity: 128
    ring_capacity: 32
    max_children: 512
```

Use `--print-reservations` on each host to see the settings its graph owner
needs. On the producer, add the following queue before creating the owner.

```cpp
options.transform_writers["camera"] = {{"tag_"}, 128, 32, 512};
```

On each receiving PC, combine all remote prefixes in a single queue.

```cpp
options.transform_writers["relay"] = {{"tag_"}, 128};
```

Only dynamic transforms travel over the relay. Static entries in a writer
queue stay local. Load shared mounts on each host outside reserved prefixes.

The [producer](../docs/transform-writers.md) claims `camera`. The relay
observes committed samples without claiming this queue. On receiving PCs
the relay claims `relay` and checks each peer's prefixes before submission.
The producer and graph owner must agree on queue names, capacities and
prefixes. The receiving graph owner chooses its own per-child history.
The root setting `import_queue_capacity` defaults to 128 samples. In a shared
ROS file it belongs under `relay`. A full queue refuses new observations
without delaying fixed edges or waiting for the consumer to catch up.

Fixed-only senders keep the TFR1 greeting and 65-byte records. A sender
with dynamic exports uses TFR2 and advertises its sorted prefixes. Dynamic
records carry the timestamp, pose and both frame names, for 67 bytes plus
the two names. Each sample keeps its own parent across a burst. Update all
peers before enabling dynamic exports. Mismatched greetings cannot establish
a compatible session.

## Start the relays

Run the corresponding command on each computer with the same shared-memory
access as the local graph owner.

```bash
shm_tf_relay --config robot.yaml --host control
shm_tf_relay --config robot.yaml --host navigation
shm_tf_relay --config robot.yaml --host perception
```

Startup order is arbitrary. The relay waits for its local graph and retries
unavailable peers independently. A host that never starts does not prevent
other hosts from exchanging data. Stop a relay with Ctrl+C.

## Build without ROS

Install a C++17 toolchain, CMake, Eigen3 and yaml-cpp development files.
From the repository root, build both native packages into one prefix.

```bash
prefix="$PWD/install/native"
cmake -S shm_tf_core -B build/core -DSHM_TF_STANDALONE=ON \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$prefix"
cmake --build build/core -j4
cmake --install build/core
cmake -S shm_tf_relay -B build/relay -DCMAKE_PREFIX_PATH="$prefix" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$prefix"
cmake --build build/relay -j4
ctest --test-dir build/relay --output-on-failure
cmake --install build/relay
export PATH="$prefix/bin:$PATH"
export LD_LIBRARY_PATH="$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

In a colcon workspace, build through `shm_tf_relay` and source the install
space. Run the executable directly.

## Loopback benchmark

For a comparison with ROS TF publication, see [DDS and relay measurements](../shm_tf_benchmarks/docs/delivery.md).

Run this after building and sourcing the workspace, or after the native
installation above. No ROS graph or running listener is needed.

```bash
shm_tf_relay_bench --hosts 4 --hz 100 --seconds 5
```

The benchmark starts one real relay process per simulated PC. Each uses a
different shared-memory namespace and loopback address (`127.0.0.1` through
`127.0.0.4`). They share a TCP port. Host 0 writes one dynamic `odom → base`
transform directly. The other hosts import it. The benchmark waits until each
receives the first sample, then measures new writes. Use `--relay PATH` to
choose a relay binary outside your PATH.

CSV output has one row per host. Host 0 shows the local reader baseline.
Latency starts just before the write and ends when the reader wakes and reads
the sample. It includes scheduling and any time spent waiting for earlier
samples in a burst. All hosts use the same monotonic clock. CPU is per relay
process as a percentage of one core, excluding the benchmark's writer and
readers. Received KiB/s counts 65 bytes per delivered transform, excluding
heartbeats and transport headers. `late` counts writes delayed by at least
one period. The benchmark allows one second for final deliveries and exits
with an error if any reader missed samples.

Add `--dynamic` to benchmark a queued detector that alternates between
two camera parents on each sample. This includes both graph workers in
the measured delivery time. CPU columns cover the relay processes alone.
Received KiB/s includes the two explicit names in this mode.

### Example results

One five-second Release run per configuration on an Intel Core i5-12500H.
Ranges show the lowest and highest per-receiver results. All 33,000 expected
remote deliveries arrived. The largest individual delay was 1.25 ms.
Loopback measures local processing and scheduling. A physical network adds
its own latency and jitter.

| Hosts |   Hz | Local p50 (µs) | Remote p50 (µs) | Remote p99 (µs) | Sender CPU | CPU per receiver |
| ----: | ---: | -------------: | --------------: | --------------: | ---------: | ---------------: |
|     2 |   50 |             64 |             365 |             658 |      0.77% |            0.29% |
|     2 |  100 |            132 |             405 |             657 |      1.56% |            0.56% |
|     2 |  500 |            113 |             315 |             595 |      4.81% |            1.80% |
|     2 | 1000 |             45 |             187 |             506 |      6.17% |            2.53% |
|     4 |   50 |             79 |         357–398 |         630–656 |      0.86% |       0.29–0.30% |
|     4 |  100 |             63 |         364–412 |         647–678 |      1.59% |       0.51–0.54% |
|     4 |  500 |             49 |         233–283 |         531–554 |      4.46% |       1.52–1.93% |
|     4 | 1000 |             32 |         153–185 |         383–404 |      7.28% |       2.24–2.70% |

## Delivery and failure behaviour

- Hosts form a mesh with one bidirectional TCP connection per pair. Only the
  configured owner exports an edge. Imported samples are never forwarded.
- The watcher sleeps on ring notifications. On wakeup the relay reads all
  retained new sequences for connected peers, including bursts. With
  `futex_waitv` it uses one watcher thread. Otherwise it uses one per fixed
  export or dynamic producer queue. A host supports 127 fixed exports and
  dynamic producer queues combined and up to 255 child prefixes.
- A dynamic producer wakes the relay after a successful graph batch,
  including the first observation of a child. The relay checks for new
  ordinary fixed rings every 250 ms. If a fixed child becomes static or
  changes parent, the relay pauses just that
  export. It resumes when the configured dynamic edge returns.
- Rejected imports such as older or conflicting timestamps produce a warning
  at most once every five seconds per imported edge. Each warning includes the
  running rejection count. The relay prints final counts when it releases the
  local graph. Identical duplicates on reconnect do not count as rejections.
- A stalled peer cannot block the others. Each connection has a bounded
  256 KiB application send queue. Dynamic records resume after the queue
  drains. Fixed record overflow drops that connection. A ring
  overrun skips overwritten samples. Idle peers exchange heartbeats. After
  three seconds without traffic the relay disconnects and retries.
- **A stale transform remains readable.** Check its timestamp if freshness
  matters. Lookups can interpolate across a network outage. Older samples
  after a remote clock rewind are subject to the normal local ring policy.
  Keep host clocks aligned and coordinate clock resets separately.
- Provision static transforms locally. Use a trusted network. The protocol is plain TCP without
  authentication or encryption.
