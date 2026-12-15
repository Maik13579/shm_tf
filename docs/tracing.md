# Tracing TF publication and waits

The optional `tf2_shm` LTTng userspace provider records when the listener processes TF samples, when writers publish samples to rings, when the graph commits, and what happens while clients wait. The trace clock measures elapsed time. The TF timestamps carried in event fields can come from wall time, simulation, or bag replay. [LTTng userspace tracing](https://lttng.org/docs/v2.13/#doc-tracing-your-own-user-application)

## Enable tracing

`TF2_SHM_ENABLE_TRACING` defaults to `OFF`. Set it to `ON` at CMake configure time to build the provider. The optional build uses LTTng-UST 2.13 or newer. From a sourced ROS workspace, build a separate overlay if you want to keep a regular build alongside it.

```bash
TF2_SHM_ENABLE_TRACING=1 rosdep install --from-paths src -riy
colcon build --base-paths src --packages-up-to tf2_shm_benchmarks tf2_shm_cli \
  --build-base build-tracing --install-base install-tracing \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DTF2_SHM_ENABLE_TRACING=ON
source install-tracing/setup.bash
```

The capture uses the `lttng` command. The summary script reads the resulting CTF trace using the `babeltrace2` or `babeltrace` command.

## Capture an example

In a shell with the tracing overlay sourced, start a userspace session and record the process and thread IDs needed to pair events.

```bash
trace_dir="$PWD/tf2-shm-trace"
lttng create tf2-shm-demo --output="$trace_dir"
lttng enable-channel --userspace --subbuf-size=64K --num-subbuf=8 channel0
lttng enable-event --userspace --channel=channel0 'tf2_shm:*'
lttng add-context --userspace --channel=channel0 --type=vpid --type=vtid
lttng start tf2-shm-demo
```

Start a listener in a second shell using the same ROS domain and overlay.

```bash
ros2 run tf2_shm_ros tf2_shm_listener --ros-args \
  -p common.shm_namespace:=trace_demo -p common.tf_topic:=/trace_demo/tf
```

In a third shell, start a blocking lookup before publishing TF. Then run the async benchmark, which also supplies the TF samples.

```bash
ros2 tf2_shm --shm-namespace trace_demo lookup map bench_0 --timeout 5 &
lookup_pid=$!
sleep 1
ros2 run tf2_shm_benchmarks tf2_shm_async shared trace_demo 16 4 25 10
wait "$lookup_pid"
```

Stop and read the trace from the first shell.

```bash
lttng stop tf2-shm-demo
lttng destroy tf2-shm-demo
ros2 run tf2_shm_benchmarks trace_summary.py "$trace_dir"
```

Add `--json` for machine-readable event counts and latency summaries. For a smaller capture, select just the events of interest when calling `lttng enable-event`, for example `tf2_shm:lookup_wait_*`.

## Events

| Event                                         | What it records                                                                                                                |
| --------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------ |
| `tf_received`                                 | One sample entering the ROS listener's insert path after it acquires the writer mutex. Includes frames, TF stamp, and type.    |
| `sample_published`                            | An accepted ordinary ring write. Includes the TF stamp, child, frame ID, instance, and whether the insertion changed topology. |
| `graph_committed`                             | A committed registry revision. Includes the instance, revision number, and frame count. A topology-changing batch commits once. |
| `direct_sample_published`                     | An accepted direct ring write. Includes the TF stamp, child, frame ID, and instance. |
| `tf_message_end`                             | The listener has finished processing one TF message. Includes its transform count. |
| `lookup_wait_begin` / `lookup_wait_end`       | One native blocking wait, including discovery or the futex fallback when used. Includes the initial status and wait outcome.   |
| `async_request` / `async_ready`               | A deferred ROS C++ request entering the pending queue and reaching callback dispatch with a resolved future.                   |
| `async_callback_begin` / `async_callback_end` | Time inside a deferred ROS C++ user callback.                                                                                  |
| `async_cancelled`                             | A pending ROS C++ request removed during cancellation or shutdown.                                                             |

A new or reparented frame needs a graph commit in addition to its ring write. Use the ring and graph events together when investigating a topology change. To measure when a whole transform chain becomes usable for a particular request, record the lookup result for its exact frame pair and TF stamp.

The summary pairs listener events by process, thread, child frame, and TF stamp. It discards unmatched inputs at each message boundary and skips ambiguous pairs when a message repeats the same child and stamp. It reports receive-to-ring-write latency separately for topology-changing samples and counts direct writes separately. It pairs blocking waits by thread and deferred requests by process and request ID. Each reported percentile uses matched events. Compare its sample counts with the event counts to spot rejected inserts, cancelled requests, or gaps in the capture.

## Cost

Tracing compiled out removes its call sites. In a trace-enabled build with recording idle, a tracepoint checks whether its event is enabled. During a capture, it also records the event and its fields. Successful lookups that complete without waiting emit no events. Recording cost depends on the event rate, fields, and session settings.

## Transform writer queues

Enable `tf2_shm:queue_*` in both the producer and the graph owner. Keep the
`vpid` and `vtid` contexts from the example above. The summary matches samples
across processes by owner instance, queue ID and sequence number. It expands
each submitted and drained range independently, so a large batch can span
several worker passes. Unmatched endpoints contribute no latency.

| Event | Meaning |
| --- | --- |
| `queue_claim` | A producer acquired the named queue. Maps its numeric ID to a name for this instance. |
| `queue_submit` | Immediately before publishing a batch. Includes the first sequence, count, generation and estimated depth. |
| `queue_refused` | No slots published. Reasons 1–5 mean full, invalid, busy, owner unavailable and stale handle. |
| `queue_notify` | The producer attempted a wake. Zero woken threads is normal while the worker is active. |
| `queue_wait_end` | The worker returned from its shared wait, including idle recovery deadlines. |
| `queue_drain` | The worker starts processing a range from one queue. |
| `queue_result` | One insertion outcome. Zero is accepted, positive codes follow `InsertStatus`, −1 is a stale clock generation and −2 is malformed data or an insertion exception. |

`queue_submit_to_drain` includes queueing and worker wakeup.
`queue_drain_to_result` includes the graph owner's batch processing.
`queue_submit_to_accept` measures accepted samples only. It ends when the
owner records the result, before any guarantee that a reader ran.
`peak_depth` is the maximum depth observed in the trace. Refusal and rejection
counts are per sample and grouped by their numeric codes.
