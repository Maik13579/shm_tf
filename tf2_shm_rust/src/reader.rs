// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::os::fd::{AsFd, BorrowedFd};

handle!(Buffer, tf2_shm_buffer, tf2_shm_buffer_destroy);
handle!(
    Cancellation,
    tf2_shm_cancellation,
    tf2_shm_cancellation_destroy
);
handle!(Request, tf2_shm_request, tf2_shm_request_destroy);

// Native readers synchronize cache access, shutdown and waiter creation.
// Cancellation is atomic and request results are protected by a mutex.
unsafe impl Sync for Buffer {}
unsafe impl Sync for Cancellation {}
unsafe impl Sync for Request {}

impl Cancellation {
    pub fn new() -> Result<Self> {
        output(|p| unsafe { ffi::tf2_shm_cancellation_create(p) }).map(Self)
    }
    pub fn cancel(&self) {
        unsafe { ffi::tf2_shm_cancel(self.0) }
    }
    pub fn cancelled(&self) -> bool {
        unsafe { ffi::tf2_shm_cancelled(self.0) != 0 }
    }
}
fn token(c: Option<&Cancellation>) -> *const ffi::tf2_shm_cancellation {
    c.map_or(ptr::null(), |v| v.0)
}
impl AsFd for Cancellation {
    fn as_fd(&self) -> BorrowedFd<'_> {
        // The token owns its eventfd until Drop.
        unsafe { BorrowedFd::borrow_raw(ffi::tf2_shm_cancellation_fd(self.0)) }
    }
}
impl AsFd for Request {
    fn as_fd(&self) -> BorrowedFd<'_> {
        // The request owns its eventfd until Drop, including after completion.
        unsafe { BorrowedFd::borrow_raw(ffi::tf2_shm_request_fd(self.0)) }
    }
}
impl Request {
    pub fn cancel(&self) {
        unsafe { ffi::tf2_shm_request_cancel(self.0) }
    }
    /// None while pending. Poll as_fd() for readability without reading it.
    pub fn try_result(&self) -> Option<Result<Pose>> {
        match output(|p| unsafe { ffi::tf2_shm_request_result(self.0, p) }) {
            Err(Error::PENDING) => None,
            result => Some(result.map(Into::into)),
        }
    }
}

#[derive(Default, Debug, Clone)]
pub struct BufferOptions {
    pub namespace: Namespace,
    pub max_retries: u32,
    pub max_depth: u32,
    pub recent_samples: Option<u32>,
    pub eager_mapping: bool,
    pub prefault: bool,
    pub disable_futex_waitv: bool,
    pub private_cache: bool,
}

/// Source-to-target lookup at one time, or across two times via a fixed frame.
#[derive(Clone, Copy, Debug)]
pub struct Query<'a> {
    pub target: &'a str,
    pub source: &'a str,
    pub time_ns: i64,
    pub fixed: Option<(&'a str, i64)>,
}
impl<'a> Query<'a> {
    pub fn new(target: &'a str, source: &'a str, time_ns: i64) -> Self {
        Self {
            target,
            source,
            time_ns,
            fixed: None,
        }
    }
    pub fn via(mut self, fixed: &'a str, target_time_ns: i64) -> Self {
        self.fixed = Some((fixed, target_time_ns));
        self
    }
    fn raw(self, strings: &mut Strings) -> Result<ffi::tf2_shm_query> {
        Ok(ffi::tf2_shm_query {
            target: strings.add(self.target)?,
            source: strings.add(self.source)?,
            source_time_ns: self.time_ns,
            fixed: match self.fixed {
                Some((s, _)) => strings.add(s)?,
                None => ptr::null(),
            },
            target_time_ns: self.fixed.map_or(0, |(_, t)| t),
        })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Frame(ffi::tf2_shm_frame_handle);
impl Frame {
    pub fn id(self) -> u32 {
        self.0.id
    }
    pub fn generation(self) -> u64 {
        self.0.generation
    }
}
/// Reusable lookup path. Handles are scoped to one graph generation.
#[derive(Clone, Copy, Debug)]
pub struct Path(ffi::tf2_shm_path);
impl Path {
    pub fn new(target: Frame, source: Frame) -> Self {
        Self(ffi::tf2_shm_path {
            target: target.0,
            source: source.0,
            ..Default::default()
        })
    }
    pub fn via(mut self, fixed: Frame, target_time_ns: i64) -> Self {
        self.0.fixed = fixed.0;
        self.0.target_time_ns = target_time_ns;
        self
    }
}

#[derive(Debug)]
pub struct FrameInfo {
    pub id: u32,
    pub parent: u32,
    pub version: u64,
    pub name: String,
    pub shm_name: String,
    pub capacity: u32,
    pub shm_offset: u32,
    pub shm_size: u64,
    pub is_static: bool,
    pub has_buffer: bool,
}
impl From<ffi::tf2_shm_frame_info> for FrameInfo {
    fn from(v: ffi::tf2_shm_frame_info) -> Self {
        Self {
            id: v.id,
            parent: v.parent,
            version: v.version,
            name: text(&v.name),
            shm_name: text(&v.shm_name),
            capacity: v.capacity,
            shm_offset: v.shm_offset,
            shm_size: v.shm_size,
            is_static: v.is_static != 0,
            has_buffer: v.has_buffer != 0,
        }
    }
}
#[derive(Debug)]
pub struct FrameHistory {
    pub frame: FrameInfo,
    pub history: FrameStats,
    pub parent_name: String,
}
#[derive(Debug)]
pub struct Inspection {
    pub result: Result<Pose>,
    pub unknown_target: bool,
    pub unknown_source: bool,
    pub child: String,
    pub current_parent: String,
    pub requested_ns: i64,
    pub history: Option<FrameStats>,
}

#[derive(Debug)]
pub struct BatchError<T> {
    pub error: Error,
    pub completed: Vec<T>,
}
impl<T> fmt::Display for BatchError<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{} after {} completed samples",
            self.error,
            self.completed.len()
        )
    }
}
impl<T: fmt::Debug> std::error::Error for BatchError<T> {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        Some(&self.error)
    }
}
pub type BatchResult<T> = std::result::Result<Vec<T>, BatchError<T>>;

impl Buffer {
    pub fn open(namespace: &Namespace) -> Result<Self> {
        Self::with_options(&BufferOptions {
            namespace: namespace.clone(),
            ..Default::default()
        })
    }
    pub fn with_options(opts: &BufferOptions) -> Result<Self> {
        let mut s = Strings::default();
        let raw = ffi::tf2_shm_buffer_options {
            namespace_options: s.namespace(&opts.namespace)?,
            max_retries: opts.max_retries,
            max_depth: opts.max_depth,
            recent_samples: opts.recent_samples.unwrap_or_default(),
            disable_recent_samples: (opts.recent_samples == Some(0)).into(),
            eager_mapping: opts.eager_mapping.into(),
            prefault: opts.prefault.into(),
            disable_futex_waitv: opts.disable_futex_waitv.into(),
            private_cache: opts.private_cache.into(),
        };
        output(|p| unsafe { ffi::tf2_shm_buffer_open_with_options(&raw, p) }).map(Self)
    }
    pub fn stop(&self) {
        unsafe { ffi::tf2_shm_buffer_stop(self.0) }
    }
    pub fn clear_cache(&self) -> Result<()> {
        check(unsafe { ffi::tf2_shm_clear_cache(self.0) })
    }
    pub fn discovery_name(&self) -> &CStr {
        unsafe { CStr::from_ptr(ffi::tf2_shm_discovery_name(self.0)) }
    }
    pub fn lookup(&self, q: Query<'_>, timeout: Duration) -> Result<Pose> {
        self.lookup_with_cancel(q, timeout, None)
    }
    pub fn lookup_with_cancel(
        &self,
        q: Query<'_>,
        timeout: Duration,
        cancel: Option<&Cancellation>,
    ) -> Result<Pose> {
        let mut s = Strings::default();
        let raw = q.raw(&mut s)?;
        let ns = nanos(timeout)?;
        output(|p| unsafe { ffi::tf2_shm_lookup_query(self.0, &raw, ns, token(cancel), p) })
            .map(Into::into)
    }
    pub fn lookup_async(&self, q: Query<'_>, timeout: Duration) -> Result<Request> {
        let mut s = Strings::default();
        let raw = q.raw(&mut s)?;
        let ns = nanos(timeout)?;
        output(|p| unsafe { ffi::tf2_shm_lookup_async(self.0, &raw, ns, p) }).map(Request)
    }
    pub fn can_transform(&self, q: Query<'_>, timeout: Duration) -> Result<()> {
        let mut s = Strings::default();
        check(unsafe { ffi::tf2_shm_can_transform(self.0, &q.raw(&mut s)?, nanos(timeout)?) })
    }
    pub fn lookup_matrix(&self, q: Query<'_>, timeout: Duration) -> Result<Matrix> {
        let mut s = Strings::default();
        let raw = q.raw(&mut s)?;
        let ns = nanos(timeout)?;
        output(|p| unsafe { ffi::tf2_shm_lookup_matrix(self.0, &raw, ns, p) })
    }
    pub fn lookup_velocity(
        &self,
        tracking: &str,
        observation: &str,
        reference: &str,
        point: ([f64; 3], &str),
        stamp: i64,
        interval: Duration,
    ) -> Result<Velocity> {
        let mut s = Strings::default();
        let (a, b, c, d) = (
            s.add(tracking)?,
            s.add(observation)?,
            s.add(reference)?,
            s.add(point.1)?,
        );
        let ns = nanos(interval)?;
        output(|p| unsafe {
            ffi::tf2_shm_lookup_velocity(self.0, a, b, c, point.0.as_ptr(), d, stamp, ns, p)
        })
    }
    pub fn frame(&self, name: &str) -> Result<Frame> {
        let mut s = Strings::default();
        let name = s.add(name)?;
        output(|p| unsafe { ffi::tf2_shm_get_frame_id(self.0, name, p) }).map(Frame)
    }
    pub fn parent(&self, child: Frame, stamp: i64) -> Result<Frame> {
        output(|p| unsafe { ffi::tf2_shm_get_parent(self.0, child.0, stamp, p) }).map(Frame)
    }
    pub fn preload(&self, frame: Frame) -> Result<()> {
        check(unsafe { ffi::tf2_shm_preload(self.0, frame.0) })
    }
    pub fn prepare(&self, target: Frame, source: Frame) -> Result<()> {
        check(unsafe { ffi::tf2_shm_prepare(self.0, target.0, source.0) })
    }
    pub fn lookup_handles(&self, path: Path, stamp: i64, timeout: Duration) -> Result<Pose> {
        let ns = nanos(timeout)?;
        output(|p| unsafe { ffi::tf2_shm_lookup_handles(self.0, &path.0, stamp, ns, p) })
            .map(Into::into)
    }
    pub fn lookup_matrices(&self, path: Path, times: &[i64]) -> BatchResult<[f64; 16]> {
        self.batch(path, times, None)
    }
    pub fn transform_points(
        &self,
        path: Path,
        times: &[i64],
        points: &[[f64; 3]],
    ) -> BatchResult<[f64; 3]> {
        self.batch(path, times, Some(points))
    }
    fn batch<const N: usize>(
        &self,
        path: Path,
        times: &[i64],
        points: Option<&[[f64; 3]]>,
    ) -> BatchResult<[f64; N]> {
        let input = match points {
            Some(data) if N == 3 && times.len() == data.len() => data.as_ptr().cast(),
            None if N == 16 => ptr::null(),
            _ => {
                return Err(BatchError {
                    error: Error::INVALID_ARGUMENT,
                    completed: Vec::new(),
                })
            }
        };
        let mut output = vec![[0.; N]; times.len()];
        let mut count = 0;
        // Nested arrays are contiguous. Input and output widths and lengths
        // were matched above before passing either pointer to C.
        let code = unsafe {
            ffi::tf2_shm_lookup_batch(
                self.0,
                &path.0,
                times.as_ptr(),
                times.len(),
                input,
                output.as_mut_ptr().cast(),
                &mut count,
            )
        };
        output.truncate(count);
        match check(code) {
            Ok(()) => Ok(output),
            Err(error) => Err(BatchError {
                error,
                completed: output,
            }),
        }
    }
    pub fn info(&self) -> Result<BufferInfo> {
        output(|p| unsafe { ffi::tf2_shm_get_buffer_info(self.0, p, ptr::null_mut()) })
    }
    pub fn incompatible_abi(&self) -> Result<Option<u32>> {
        let mut abi = 0;
        let result = output(|p| unsafe { ffi::tf2_shm_get_buffer_info(self.0, p, &mut abi) });
        if abi != 0 {
            Ok(Some(abi))
        } else {
            result.map(|_| None)
        }
    }
    pub fn topology(&self) -> Result<Vec<FrameInfo>> {
        let frames =
            array(|p, n, count| unsafe { ffi::tf2_shm_frame_topology(self.0, p, n, count) })?;
        Ok(frames.into_iter().map(Into::into).collect())
    }
    pub fn frame_history(&self, name: &str) -> Result<FrameHistory> {
        let mut s = Strings::default();
        let name = s.add(name)?;
        let v = output(|p| unsafe { ffi::tf2_shm_get_frame_history(self.0, name, p) })?;
        Ok(v.into())
    }
    pub fn frame_histories(&self) -> Result<Vec<FrameHistory>> {
        let histories =
            array(|p, n, count| unsafe { ffi::tf2_shm_frame_histories(self.0, p, n, count) })?;
        Ok(histories.into_iter().map(Into::into).collect())
    }
    pub fn frame_chain(&self, q: Query<'_>) -> Result<Vec<String>> {
        let mut s = Strings::default();
        let q = q.raw(&mut s)?;
        let chain =
            array(|p, n, count| unsafe { ffi::tf2_shm_frame_chain(self.0, &q, p, n, count) })?;
        Ok(chain.iter().map(|name| text(&name.value)).collect())
    }
    pub fn inspect_lookup(&self, target: &str, source: &str, stamp: i64) -> Result<Inspection> {
        let mut s = Strings::default();
        let (a, b) = (s.add(target)?, s.add(source)?);
        let v = output(|p| unsafe { ffi::tf2_shm_inspect_lookup(self.0, a, b, stamp, p) })?;
        Ok(Inspection {
            result: check(v.status).map(|_| v.pose.into()),
            unknown_target: v.unknown_target != 0,
            unknown_source: v.unknown_source != 0,
            child: text(&v.child),
            current_parent: text(&v.current_parent),
            requested_ns: v.requested_ns,
            history: (v.has_history != 0).then_some(v.history),
        })
    }
    pub fn wait_for_graph_change(
        &self,
        since: GraphVersion,
        timeout: Duration,
        cancel: Option<&Cancellation>,
    ) -> Result<GraphVersion> {
        let ns = nanos(timeout)?;
        output(|p| unsafe {
            ffi::tf2_shm_wait_for_graph_change(self.0, since, ns, token(cancel), p)
        })
    }
    pub fn wait_for_transform_change(
        &self,
        target: &str,
        source: &str,
        previous: Option<Pose>,
        timeout: Duration,
        cancel: Option<&Cancellation>,
    ) -> Result<Pose> {
        let mut s = Strings::default();
        let (a, b) = (s.add(target)?, s.add(source)?);
        let ns = nanos(timeout)?;
        let last = previous.map(|p| p.raw());
        output(|p| unsafe {
            ffi::tf2_shm_wait_for_transform_change(
                self.0,
                a,
                b,
                last.as_ref().map_or(ptr::null(), ptr::from_ref),
                ns,
                token(cancel),
                p,
            )
        })
        .map(Into::into)
    }
}

impl From<ffi::tf2_shm_frame_history> for FrameHistory {
    fn from(v: ffi::tf2_shm_frame_history) -> Self {
        Self {
            frame: v.frame.into(),
            history: v.history,
            parent_name: text(&v.parent_name),
        }
    }
}
