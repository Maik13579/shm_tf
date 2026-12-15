// SPDX-License-Identifier: Apache-2.0
use std::time::Duration;
use tf2_shm::{Buffer, GraphWriter, Namespace, Pose, Query, Result, Update};

fn main() -> Result<()> {
    let ns = Namespace::new(format!("rust_demo_{}", std::process::id()));
    let mut owner = GraphWriter::open(&ns)?;
    let pose = Pose {
        translation: [0.3, 0.0, 0.8],
        ..Pose::default()
    };
    owner.insert(Update::fixed("base", "lidar", pose))?;
    let reader = Buffer::open(&ns)?;
    let mount = reader.lookup(Query::new("base", "lidar", 0), Duration::ZERO)?;
    println!("Lidar position in base (m): {:?}", mount.translation);
    Ok(())
}
