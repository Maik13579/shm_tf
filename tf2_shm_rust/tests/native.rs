// SPDX-License-Identifier: Apache-2.0
use std::{
    os::fd::{AsFd, AsRawFd},
    time::Duration,
};
use tf2_shm::*;

const NOW: Duration = Duration::ZERO;
const WAIT: Duration = Duration::from_secs(2);
const SEC: i64 = 1_000_000_000;
fn namespace() -> Namespace {
    Namespace::new(format!(
        "rust_{}_{}",
        std::process::id(),
        monotonic_now_ns()
    ))
}
fn pose(x: i64) -> Pose {
    Pose {
        timestamp_ns: x * SEC,
        translation: [x as f64, 0., 0.],
        ..Pose::default()
    }
}

#[test]
fn lookup_history_and_time_travel() -> Result<()> {
    let ns = namespace();
    let mut owner = GraphWriter::with_options(&WriterOptions {
        namespace: ns.clone(),
        capacities: vec![("odom", 8)],
        preallocate_configured: true,
        ..Default::default()
    })?;
    let reader = Buffer::open(&ns)?;
    let version = reader.info()?.version;
    let results = owner.insert_batch(&[
        Update::new("map", "odom", pose(1)),
        Update::new("map", "odom", pose(3)),
        Update::new("map", "odom", pose(2)),
    ])?;
    assert_eq!(results[0].status, Ok(()));
    assert_eq!(results[1].previous_ns, SEC);
    assert_eq!(results[2].status, Err(Error::OLDER));
    owner.heartbeat()?;
    assert_ne!(
        reader.wait_for_graph_change(version, NOW, None)?.revision,
        version.revision
    );
    let query = Query::new("map", "odom", 2 * SEC);
    reader.can_transform(query, NOW)?;
    assert_eq!(reader.lookup(query, NOW)?, pose(2));
    assert_eq!(reader.lookup_matrix(query, NOW)?.values[3], 2.);
    let advanced = Query::new("odom", "odom", 3 * SEC).via("map", SEC);
    assert_eq!(reader.lookup(advanced, NOW)?.translation[0], 2.);
    let map = reader.frame("map")?;
    let odom = reader.frame("odom")?;
    assert_eq!(reader.parent(odom, 0)?.id(), map.id());
    reader.preload(odom)?;
    reader.prepare(map, odom)?;
    let path = Path::new(map, odom);
    assert_eq!(reader.lookup_handles(path, SEC, NOW)?, pose(1));
    let err = reader
        .lookup_matrices(path, &[SEC, 2 * SEC, 4 * SEC])
        .unwrap_err();
    assert_eq!(err.error, Error::FUTURE);
    assert_eq!(err.completed.len(), 2);
    assert_eq!(err.completed[1][3], 2.);
    let points = reader
        .transform_points(
            Path::new(odom, odom).via(map, SEC),
            &[3 * SEC],
            &[[1., 0., 0.]],
        )
        .unwrap();
    assert_eq!(points[0], [3., 0., 0.]);
    assert!(reader.transform_points(path, &[0], &[]).is_err());
    assert_eq!(
        reader
            .lookup_velocity("odom", "map", "map", ([0.; 3], "odom"), 2 * SEC, WAIT)?
            .linear[0],
        1.
    );
    assert_eq!(reader.frame_history("odom")?.frame.capacity, 8);
    assert_eq!(reader.frame_chain(query)?.len(), 2);
    assert_eq!(reader.topology()?.len(), 2);
    assert_eq!(reader.frame_histories()?.len(), 2);
    assert_eq!(
        reader.inspect_lookup("map", "odom", 4 * SEC)?.result,
        Err(Error::FUTURE)
    );
    assert_eq!(owner.graph()?.abi, registry_abi_version());
    assert_eq!(owner.frame_stats(odom.id())?.retained, 2);
    assert_eq!(owner.stats()?.accepted, 2);
    assert!(reader.incompatible_abi()?.is_none());
    reader.clear_cache()?;
    owner.reset()?;
    assert!(reader.lookup(query, NOW).is_err());
    Ok(())
}

#[test]
fn direct_and_queued_updates() -> Result<()> {
    let ns = namespace();
    let owner = GraphWriter::with_options(&WriterOptions {
        namespace: ns.clone(),
        direct_writers: vec![DirectEdge {
            parent: "map",
            child: "odom",
            capacity: 8,
        }],
        transform_writers: vec![TransformQueue {
            name: "camera",
            child_prefixes: vec!["tag/", "mount/"],
            queue_capacity: 8,
            ..Default::default()
        }],
        ..Default::default()
    })?;
    assert!(owner.is_delegated("odom")? && owner.is_delegated("tag/42")?);
    let reader = Buffer::open(&ns)?;
    let mut direct = DirectRingWriter::open(&ns, "map", "odom")?;
    assert!(matches!(
        DirectRingWriter::open(&ns, "map", "odom"),
        Err(Error::BUSY)
    ));
    direct.insert(pose(1))?;
    let monitor = QueueMonitor::open(&ns, reader.info()?.version.instance, "camera", 8)?;
    let observed = monitor.observe();
    assert_eq!(monitor.wait(observed, NOW), Err(Error::TIMEOUT));
    let mut queue = TransformWriter::open(&ns, "camera")?;
    queue.try_enqueue(Update::fixed("odom", "mount/left", pose(2)))?;
    monitor.wait(observed, WAIT)?;
    queue.try_enqueue_batch(&[Update::new("mount/left", "tag/42", pose(1))])?;
    assert_eq!(
        reader
            .lookup(Query::new("map", "tag/42", SEC), WAIT)?
            .translation[0],
        4.
    );
    assert_eq!(owner.queue_stats("camera")?.submitted, 2);
    assert_eq!(owner.queues()?[0].0, "camera");
    drop(direct);
    DirectRingWriter::open(&ns, "map", "odom")?.insert(pose(2))?;
    owner.stop();
    Ok(())
}

#[test]
fn requests_and_cancellation() -> Result<()> {
    let ns = namespace();
    let mut owner = GraphWriter::open(&ns)?;
    let reader = Buffer::open(&ns)?;
    let query = Query::new("map", "odom", SEC);
    let pending = reader.lookup_async(query, WAIT)?;
    let cancelled = reader.lookup_async(query, WAIT)?;
    assert!(pending.try_result().is_none());
    assert!(pending.as_fd().as_raw_fd() >= 0);
    cancelled.cancel();
    assert_eq!(cancelled.try_result(), Some(Err(Error::CANCELLED)));
    owner.insert(Update::new("map", "odom", pose(1)))?;
    let end = std::time::Instant::now() + WAIT;
    while pending.try_result().is_none() && std::time::Instant::now() < end {
        std::thread::sleep(Duration::from_millis(1));
    }
    assert_eq!(pending.try_result(), Some(Ok(pose(1))));
    assert_eq!(
        reader.lookup_async(query, NOW)?.try_result(),
        Some(Ok(pose(1)))
    );
    let last = reader.wait_for_transform_change("map", "odom", None, NOW, None)?;
    let cancel = Cancellation::new()?;
    std::thread::scope(|scope| {
        let waiter = scope.spawn(|| {
            reader.wait_for_transform_change("map", "odom", Some(last), WAIT, Some(&cancel))
        });
        cancel.cancel();
        assert_eq!(waiter.join().unwrap(), Err(Error::CANCELLED));
    });
    assert!(cancel.cancelled());
    reader.stop();
    assert_eq!(reader.lookup(query, NOW), Err(Error::STOPPED));
    Ok(())
}

#[test]
fn pending_requests_survive_reader_shutdown() -> Result<()> {
    for disable_futex_waitv in [false, true] {
        let reader = Buffer::with_options(&BufferOptions {
            namespace: namespace(),
            disable_futex_waitv,
            recent_samples: Some(0),
            ..Default::default()
        })?;
        let missing = String::from("missing");
        let request = reader.lookup_async(Query::new("map", &missing, 0), WAIT)?;
        drop(missing);
        drop(reader);
        let end = std::time::Instant::now() + WAIT;
        while request.try_result().is_none() && std::time::Instant::now() < end {
            std::thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(request.try_result(), Some(Err(Error::STOPPED)));
    }
    Ok(())
}

#[test]
fn validate_inputs_and_pose_math() -> Result<()> {
    let reader = Buffer::open(&namespace())?;
    assert_eq!(
        reader.lookup(Query::new("a\0b", "c", 0), NOW),
        Err(Error::INVALID_ARGUMENT)
    );
    assert_eq!(
        reader.lookup(Query::new("a", "b", 0), Duration::MAX),
        Err(Error::INVALID_ARGUMENT)
    );
    assert_eq!(pose(1).interpolate(pose(3), 0.5)?, pose(2));
    assert_eq!(pose(1).normalized()?.apply([1., 0., 0.])?, [2., 0., 0.]);
    assert_eq!(pose(1).compose(pose(1).inverse()?)?.translation, [0.; 3]);
    assert_eq!(pose(1).matrix()?.values[3], 1.);
    assert_eq!(ring_size_bytes(3), Err(Error::INVALID_ARGUMENT));
    Ok(())
}

#[cfg(feature = "model")]
#[test]
fn static_model() -> Result<()> {
    let ns = namespace();
    let mut owner = GraphWriter::open(&ns)?;
    let mut model = Model::new()?;
    model.add("base", "camera", pose(1))?;
    let mut patch = Model::new()?;
    patch.add("base", "camera", pose(2))?;
    model.merge(&patch)?;
    assert_eq!(model.transforms()?[0].child, "camera");
    model.apply(&mut owner)?;
    assert_eq!(
        Buffer::open(&ns)?
            .lookup(Query::new("base", "camera", 0), NOW)?
            .translation[0],
        2.
    );
    Ok(())
}
