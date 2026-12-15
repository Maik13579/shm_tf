// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
use super::*;

handle!(GraphWriter, tf2_shm_writer, tf2_shm_writer_destroy);
handle!(
    DirectRingWriter,
    tf2_shm_ring_writer,
    tf2_shm_ring_writer_destroy
);
handle!(
    TransformWriter,
    tf2_shm_transform_writer,
    tf2_shm_transform_writer_destroy
);
handle!(
    QueueMonitor,
    tf2_shm_queue_monitor,
    tf2_shm_queue_monitor_destroy
);

#[derive(Clone, Copy, Debug)]
pub struct DirectEdge<'a> {
    pub parent: &'a str,
    pub child: &'a str,
    pub capacity: u32,
}
#[derive(Default, Debug, Clone)]
pub struct TransformQueue<'a> {
    pub name: &'a str,
    pub child_prefixes: Vec<&'a str>,
    pub queue_capacity: u32,
    pub ring_capacity: u32,
    pub max_children: u32,
}
/// Zero-valued numeric options use the C defaults.
#[derive(Default, Debug, Clone)]
pub struct WriterOptions<'a> {
    pub namespace: Namespace,
    pub max_frames: u32,
    pub default_capacity: u32,
    pub liveness_lease_ms: u32,
    pub max_shm_bytes: u64,
    pub direct_writers: Vec<DirectEdge<'a>>,
    pub transform_writers: Vec<TransformQueue<'a>>,
    pub capacities: Vec<(&'a str, u32)>,
    pub preallocate_configured: bool,
}
#[derive(Clone, Copy, Debug)]
pub struct Update<'a> {
    pub parent: &'a str,
    pub child: &'a str,
    pub pose: Pose,
    pub is_static: bool,
}
impl<'a> Update<'a> {
    pub fn new(parent: &'a str, child: &'a str, pose: Pose) -> Self {
        Self {
            parent,
            child,
            pose,
            is_static: false,
        }
    }
    pub fn fixed(parent: &'a str, child: &'a str, pose: Pose) -> Self {
        Self {
            parent,
            child,
            pose,
            is_static: true,
        }
    }
}
#[derive(Debug)]
pub struct Insertion {
    pub status: Result<()>,
    pub topology_changed: bool,
    pub previous_ns: i64,
}
#[derive(Debug)]
pub struct Graph {
    pub instance_id: String,
    pub revision: u64,
    pub abi: u32,
    pub frames: Vec<FrameInfo>,
}
fn updates_raw(
    s: &mut Strings,
    updates: &[Update<'_>],
) -> Result<Vec<ffi::tf2_shm_transform_update>> {
    updates
        .iter()
        .map(|u| {
            Ok(ffi::tf2_shm_transform_update {
                parent: s.add(u.parent)?,
                child: s.add(u.child)?,
                pose: u.pose.raw(),
                is_static: u.is_static.into(),
            })
        })
        .collect()
}
impl GraphWriter {
    pub fn open(namespace: &Namespace) -> Result<Self> {
        Self::with_options(&WriterOptions {
            namespace: namespace.clone(),
            ..Default::default()
        })
    }
    pub fn with_options(opts: &WriterOptions<'_>) -> Result<Self> {
        let mut s = Strings::default();
        let mut edges = Vec::new();
        for edge in &opts.direct_writers {
            edges.push(ffi::tf2_shm_direct_edge {
                parent: s.add(edge.parent)?,
                child: s.add(edge.child)?,
                capacity: edge.capacity,
            });
        }
        let mut capacities = Vec::new();
        for &(child, capacity) in &opts.capacities {
            capacities.push(ffi::tf2_shm_capacity {
                child: s.add(child)?,
                capacity,
            });
        }
        let mut queues = Vec::new();
        let mut prefix_storage = Vec::new();
        for queue in &opts.transform_writers {
            let prefixes = queue
                .child_prefixes
                .iter()
                .map(|name| s.add(name))
                .collect::<Result<Vec<_>>>()?;
            queues.push(ffi::tf2_shm_transform_queue {
                name: s.add(queue.name)?,
                child_prefixes: prefixes.as_ptr(),
                prefix_count: prefixes.len(),
                queue_capacity: queue.queue_capacity,
                ring_capacity: queue.ring_capacity,
                max_children: queue.max_children,
            });
            prefix_storage.push(prefixes);
        }
        let raw = ffi::tf2_shm_writer_config {
            options: ffi::tf2_shm_writer_options {
                namespace_options: s.namespace(&opts.namespace)?,
                max_frames: opts.max_frames,
                default_capacity: opts.default_capacity,
                liveness_lease_ms: opts.liveness_lease_ms,
                max_shm_bytes: opts.max_shm_bytes,
            },
            edges: edges.as_ptr(),
            edge_count: edges.len(),
            queues: queues.as_ptr(),
            queue_count: queues.len(),
            capacities: capacities.as_ptr(),
            capacity_count: capacities.len(),
            preallocate_configured: opts.preallocate_configured.into(),
        };
        // C copies the configuration before any backing arrays or strings drop.
        output(|p| unsafe { ffi::tf2_shm_writer_open_configured(&raw, p) }).map(Self)
    }
    pub fn insert(&mut self, update: Update<'_>) -> Result<()> {
        let mut s = Strings::default();
        check(unsafe {
            ffi::tf2_shm_writer_insert(
                self.0,
                s.add(update.parent)?,
                s.add(update.child)?,
                &update.pose.raw(),
                update.is_static.into(),
            )
        })
    }
    /// Check every returned status. Valid rows can succeed independently.
    pub fn insert_batch(&mut self, updates: &[Update<'_>]) -> Result<Vec<Insertion>> {
        let mut strings = Strings::default();
        let rows = updates_raw(&mut strings, updates)?;
        let mut results = vec![ffi::tf2_shm_insertion::default(); rows.len()];
        check(unsafe {
            ffi::tf2_shm_writer_insert_detailed(
                self.0,
                rows.as_ptr(),
                rows.len(),
                results.as_mut_ptr(),
            )
        })?;
        Ok(results
            .into_iter()
            .map(|v| Insertion {
                status: check(v.status),
                topology_changed: v.topology_changed != 0,
                previous_ns: v.previous_ns,
            })
            .collect())
    }
    pub fn is_delegated(&self, child: &str) -> Result<bool> {
        let mut s = Strings::default();
        let name = s.add(child)?;
        output(|p| unsafe { ffi::tf2_shm_writer_is_delegated(self.0, name, p) }).map(|v| v != 0)
    }
    pub fn queue_stats(&self, name: &str) -> Result<QueueStats> {
        let mut s = Strings::default();
        let name = s.add(name)?;
        output(|p| unsafe { ffi::tf2_shm_writer_queue_stats(self.0, name, p) })
    }
    pub fn queues(&self) -> Result<Vec<(String, QueueStats)>> {
        let queues =
            array(|p, n, count| unsafe { ffi::tf2_shm_writer_queues(self.0, p, n, count) })?;
        Ok(queues
            .into_iter()
            .map(|q| (text(&q.name), q.stats))
            .collect())
    }
    pub fn stats(&self) -> Result<WriterStats> {
        output(|p| unsafe { ffi::tf2_shm_writer_get_stats(self.0, p) })
    }
    pub fn frame_stats(&self, id: u32) -> Result<FrameStats> {
        output(|p| unsafe { ffi::tf2_shm_writer_frame_stats(self.0, id, p) })
    }
    pub fn graph(&self) -> Result<Graph> {
        let mut graph = ffi::tf2_shm_graph_info::default();
        let frames = array(|p, n, count| unsafe {
            ffi::tf2_shm_writer_graph(self.0, &mut graph, p, n, count)
        })?;
        Ok(Graph {
            instance_id: text(&graph.instance_id),
            revision: graph.revision,
            abi: graph.abi,
            frames: frames.into_iter().map(Into::into).collect(),
        })
    }
    pub fn heartbeat(&mut self) -> Result<()> {
        check(unsafe { ffi::tf2_shm_writer_heartbeat(self.0) })
    }
    pub fn reset(&mut self) -> Result<()> {
        check(unsafe { ffi::tf2_shm_writer_reset(self.0) })
    }
    pub fn stop(self) {
        unsafe { ffi::tf2_shm_writer_stop(self.0) }
    }
}

impl DirectRingWriter {
    pub fn open(namespace: &Namespace, parent: &str, child: &str) -> Result<Self> {
        let mut s = Strings::default();
        let ns = s.namespace(namespace)?;
        let (a, b) = (s.add(parent)?, s.add(child)?);
        output(|p| unsafe { ffi::tf2_shm_ring_writer_open(&ns, a, b, p) }).map(Self)
    }
    pub fn insert(&mut self, pose: Pose) -> Result<()> {
        check(unsafe { ffi::tf2_shm_ring_writer_insert(self.0, &pose.raw()) })
    }
}

impl TransformWriter {
    pub fn open(namespace: &Namespace, name: &str) -> Result<Self> {
        let mut s = Strings::default();
        let ns = s.namespace(namespace)?;
        let name = s.add(name)?;
        output(|p| unsafe { ffi::tf2_shm_transform_writer_open(&ns, name, p) }).map(Self)
    }
    /// Success means queued. The owner validates the update separately.
    pub fn try_enqueue(&mut self, u: Update<'_>) -> Result<()> {
        let mut s = Strings::default();
        let enqueue = if u.is_static {
            ffi::tf2_shm_transform_writer_try_enqueue_static
        } else {
            ffi::tf2_shm_transform_writer_try_enqueue
        };
        check(unsafe { enqueue(self.0, s.add(u.parent)?, s.add(u.child)?, &u.pose.raw()) })
    }
    pub fn try_enqueue_batch(&mut self, updates: &[Update<'_>]) -> Result<()> {
        let mut s = Strings::default();
        let rows = updates_raw(&mut s, updates)?;
        check(unsafe {
            ffi::tf2_shm_transform_writer_try_enqueue_batch(self.0, rows.as_ptr(), rows.len())
        })
    }
}
impl QueueMonitor {
    pub fn open(namespace: &Namespace, instance: u64, name: &str, capacity: u32) -> Result<Self> {
        let mut s = Strings::default();
        let ns = s.namespace(namespace)?;
        let name = s.add(name)?;
        output(|p| unsafe { ffi::tf2_shm_queue_monitor_open(&ns, instance, name, capacity, p) })
            .map(Self)
    }
    pub fn observe(&self) -> u32 {
        unsafe { ffi::tf2_shm_queue_monitor_observe(self.0) }
    }
    pub fn wait(&self, observed: u32, timeout: Duration) -> Result<()> {
        check(unsafe { ffi::tf2_shm_queue_monitor_wait(self.0, observed, nanos(timeout)?) })
    }
}

#[cfg(feature = "model")]
handle!(Model, tf2_shm_model, tf2_shm_model_destroy);
#[cfg(feature = "model")]
impl Model {
    pub fn new() -> Result<Self> {
        output(|p| unsafe { ffi::tf2_shm_model_create(p) }).map(Self)
    }
    pub fn supports(format: &str) -> Result<bool> {
        let mut s = Strings::default();
        Ok(unsafe { ffi::tf2_shm_model_supports(s.add(format)?) != 0 })
    }
    pub fn load_file(&mut self, path: &str, prefix: &str) -> Result<()> {
        let mut s = Strings::default();
        check(unsafe { ffi::tf2_shm_model_load_file(self.0, s.add(path)?, s.add(prefix)?) })
    }
    pub fn load_string(&mut self, text: &str, format: &str, prefix: &str) -> Result<()> {
        let mut s = Strings::default();
        check(unsafe {
            ffi::tf2_shm_model_load_string(self.0, s.add(text)?, s.add(format)?, s.add(prefix)?)
        })
    }
    pub fn add(&mut self, parent: &str, child: &str, pose: Pose) -> Result<()> {
        let mut s = Strings::default();
        check(unsafe { ffi::tf2_shm_model_add(self.0, s.add(parent)?, s.add(child)?, &pose.raw()) })
    }
    pub fn merge(&mut self, other: &Model) -> Result<()> {
        check(unsafe { ffi::tf2_shm_model_merge(self.0, other.0) })
    }
    /// Borrow the parsed names. Mutating the model requires an exclusive borrow.
    pub fn transforms(&self) -> Result<Vec<Update<'_>>> {
        let count = unsafe { ffi::tf2_shm_model_size(self.0) };
        (0..count)
            .map(|i| {
                let row = output(|p| unsafe { ffi::tf2_shm_model_get(self.0, i, p) })?;
                // The model keeps its C strings alive until mutation or Drop.
                let parent = unsafe { CStr::from_ptr(row.parent) }
                    .to_str()
                    .map_err(|_| Error::INVALID_ARGUMENT)?;
                let child = unsafe { CStr::from_ptr(row.child) }
                    .to_str()
                    .map_err(|_| Error::INVALID_ARGUMENT)?;
                Ok(Update::fixed(parent, child, row.pose.into()))
            })
            .collect()
    }
    pub fn apply(&self, writer: &mut GraphWriter) -> Result<()> {
        check(unsafe { ffi::tf2_shm_model_apply(self.0, writer.0) })
    }
}
