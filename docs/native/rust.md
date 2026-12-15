# Standalone Rust

Cargo is Rust's build and dependency manager. A Rust library is called a
crate. This repository includes a crate named `tf2-shm` that links to
`libtf2_shm_c.so`. The C++ core handles shared memory and lookup math.

## Run your first lookup

[Build the C++ core and C library](install.md#c-core) from the same
checkout. You need a stable Rust toolchain with Cargo, plus Clang and
libclang development headers to generate the C bindings. The commands
below assume the standalone installation prefix used in that guide.
Run them from the repository root.

```bash
export TF2_SHM_PREFIX="$PWD/build/standalone/install"
export LD_LIBRARY_PATH="$TF2_SHM_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cargo run --manifest-path tf2_shm_rust/Cargo.toml --locked --example lookup
```

The [example](../../tf2_shm_rust/examples/lookup.rs) owns a temporary
graph, inserts a fixed lidar mount, reads it back and releases the graph
when the program exits. No listener or server is needed.

```text
Lidar position in base (m): [0.3, 0.0, 0.8]
```

`TF2_SHM_PREFIX` tells Cargo where to find the native headers and library.
`LD_LIBRARY_PATH` lets the running program find the library. Repeat the
exports in a new terminal. With a sourced colcon workspace, set
`TF2_SHM_PREFIX="$(ros2 pkg prefix tf2_shm_c)"` and export it instead.
Colcon builds the C library. Cargo builds the Rust crates separately.

## Read an existing graph

In your application's `Cargo.toml`, add a local dependency under
`[dependencies]`. Adjust the path relative to that file.

```toml
[dependencies]
tf2-shm = { path = "../tf2_shm/tf2_shm_rust" }
```

The import uses an underscore. In `src/main.rs`, match the namespace,
prefix and domain of your [server](../../tf2_shm_server/README.md),
[listener](../../tf2_shm_ros/README.md) or embedded owner.

```rust
use std::time::Duration;
use tf2_shm::{Buffer, Namespace, Query, Result};

fn main() -> Result<()> {
    let reader = Buffer::open(&Namespace::default())?;
    let query = Query::new("map", "base_link", 0);
    let pose = reader.lookup(query, Duration::from_millis(100))?;
    println!("{:?}", pose.translation);
    Ok(())
}
```

Run `cargo run` from your application. The target frame comes first.
Timestamp zero asks for the latest common time. For a sensor observation,
give its acquisition time in nanoseconds. The timeout is a separate
monotonic duration. The `?` operator returns an error to the caller if
opening the buffer or looking up the pose fails.

## Write one configured edge

Reserve `odom -> base_link` in the [owner configuration](../direct-writers.md).
Open the handle once. At each update, pass a pose with the measurement
timestamp and a unit quaternion. This function takes a sample from the
caller and writes it to an already open ring.

```rust
use tf2_shm::{DirectRingWriter, Namespace, Pose, Result};

fn open_odometry() -> Result<DirectRingWriter> {
    DirectRingWriter::open(&Namespace::default(), "odom", "base_link")
}

fn publish(writer: &mut DirectRingWriter, stamp_ns: i64, x: f64) -> Result<()> {
    writer.insert(Pose {
        timestamp_ns: stamp_ns,
        translation: [x, 0.0, 0.0],
        ..Pose::default()
    })
}
```

## Queue a detection

For children that can appear or change parents, configure a
[transform writer](../transform-writers.md). Here the owner grants the
`camera` queue the `tag/` child prefix.

```rust
use tf2_shm::{Namespace, Pose, Result, TransformWriter, Update};

fn open_camera() -> Result<TransformWriter> {
    TransformWriter::open(&Namespace::default(), "camera")
}

fn detect(writer: &mut TransformWriter, pose: Pose) -> Result<()> {
    writer.try_enqueue(Update::new("camera_link", "tag/42", pose))
}
```

Success means the sample entered the queue. The graph owner processes it
later. Reopen either kind of writer after the graph owner restarts.
Rust releases each handle automatically when it goes out of scope.

[Rust API reference](../api/rust.md) · [Static models](../model-loaders.md#rust)
