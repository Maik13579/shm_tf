# tf2_shm_cli

`ros2 tf2_shm` inspects a local listener’s shared-memory graph. Use it to find frame names, see how much history is available, or look up a transform. Run `ros2 tf2_shm --help` for the commands and connection options.

## Inspect frames and memory

```bash
ros2 tf2_shm tree
ros2 tf2_shm tree base_link
ros2 tf2_shm watch-tree
ros2 tf2_shm list
ros2 tf2_shm info
ros2 tf2_shm info base_link
ros2 tf2_shm info --readers
```

`tree` shows current parent relationships. `list` includes frames that have been registered and are still waiting for their first transform. Both read the registry without opening transform histories.

`watch-tree` prints the initial frame graph, then reports added frames,
parent and ring-type changes, and listener restarts. It sleeps between
registry notifications. Several rapid changes may appear together when the
command reads the latest graph. Press Ctrl+C to exit.

`info` shows the listener instance, frame counts, and `/dev/shm` totals. `reserved_shm_size` is the active listener’s footprint, including discovery, the registry, preallocated rings, and page rounding. `published_ring_size` and `registry_size` are logical object sizes. The filesystem totals cover all users of `/dev/shm`. Add a frame name to see just that frame’s capacity and retained time range.

`info --readers` shows the PID, process name, registry attachment, and number
of distinct rings mapped by each visible reader of the selected listener.
Clients using lazy mapping can appear with zero rings. The scan counts only
read-only mappings of the current listener and skips the CLI’s own process.
Linux permissions and PID namespaces can limit which processes are visible.

## Size your transform history

With the listener running, generate a parameter file for a 10-second target history:

```bash
ros2 tf2_shm recommend-capacities 10 > ring-capacities.yaml
```

Each dynamic child frame gets a capacity rounded up to a power of two. Its
comment shows the measured TF rate, the minimum number of samples for the target
duration, and the ring’s reserved size in shared memory. The command estimates
the rate from samples the listener currently retains. Run it during representative
traffic so the estimate reflects normal publishing rates.

Static frames use a single sample. Dynamic frames with too little history to
estimate a rate are listed in comments and keep their usual capacity.

Pass `ring-capacities.yaml` to the listener as a ROS parameter file. To keep
your existing listener settings, pass it after your usual parameter file with
another `--params-file ring-capacities.yaml`. See [Listener configuration](../tf2_shm_ros/README.md).

## Diagnose a problem

```bash
ros2 tf2_shm doctor
ros2 tf2_shm doctor map base_link
ros2 tf2_shm doctor map base_link --time-ns 12400000000
```

`doctor` shows the selected domain, namespace, and prefix, then checks whether the listener is active and the registry is readable. If discovery is missing, it prints the expected `/dev/shm` path. It warns if the registry is empty or full, or if `/dev/shm` has 5% or less space available.

If the registry ABI differs, `doctor` prints the listener's ABI and the ABI the client expects. Update the listener, clients, and direct writers to matching versions.

It also checks whether the current process can use `futex_waitv()` for shared async waiting. If the syscall is unavailable or blocked by the container, async requests use individual waits and `doctor` reports a warning.

Add a target and source to check a real lookup. `doctor` reports unknown frames, disconnected paths, and lookup times outside retained history. For a history error it names the child ring and shows the available time range when it can verify the bounds. A timestamp is evaluated against stored TF samples, which also works with simulation time and bag replay.

The command runs once without waiting for transforms. It exits with `1` when a check fails and `0` when the checks pass. Warnings alone leave the exit code at `0`.

## Look up a transform

```bash
ros2 tf2_shm lookup map base_link
ros2 tf2_shm lookup map base_link --time-ns 2000000000 --timeout 0.1
ros2 tf2_shm lookup-full map base_link odom --target-time-ns 2000000000 --source-time-ns 1000000000
ros2 tf2_shm chain map base_link
ros2 tf2_shm watch map base_link --rate 5
```

Pass the target before the source. The pose maps the source into the target. Times use integer nanoseconds. Omit a time or use zero to request the latest transform. `lookup-full` takes a fixed frame as its third argument, and `--timeout` is in seconds.

`chain` prints one frame per line in source-to-target order. `watch` waits for
the first available transform, then prints when the pose or timestamp changes.
`--rate` sets the maximum print rate in Hz and defaults to 1. Faster updates
are coalesced into the latest available transform. The command sleeps on
shared-memory notifications when caught up. Press Ctrl+C to exit.

## Select a listener

Put connection options before the command. The default domain comes from `ROS_DOMAIN_ID` or falls back to `0`. The default namespace is `default`, and the default prefix is `tf2_shm`. With ROS 2 shell completion enabled, frame names complete from the selected listener’s registry.

```bash
ros2 tf2_shm --domain-id 7 --shm-namespace robot_a tree
```
