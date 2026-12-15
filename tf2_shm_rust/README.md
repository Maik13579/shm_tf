# tf2-shm for Rust

Read the same transform history as a C, C++, Python or ROS 2 process on
Linux. A Rust application can also own the graph or publish to a reserved
ring or input queue. No ROS runtime is required.

[Getting started](../docs/native/rust.md) · [Rust API](../docs/api/rust.md) ·
[Runnable example](examples/lookup.rs)

This Cargo workspace contains two crates. Use `tf2-shm` in applications
and import it as `tf2_shm`. Its private calls into `tf2-shm-sys` use the
installed [C library](../tf2_shm_c/README.md). Cargo generates the raw
declarations from the installed headers during the build.

After [installing the native libraries](../docs/native/install.md#native-rust)
and exporting both paths, run in this directory.

```bash
cargo run --locked --example lookup
cargo test --locked --workspace
cargo doc --no-deps -p tf2-shm
```

The optional `model` feature requires a C library built with model support.
