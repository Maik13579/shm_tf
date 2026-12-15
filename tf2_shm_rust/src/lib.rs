// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

//! Safe native readers and writers for the installed tf2_shm C library.
//! Timestamps are nanoseconds. Zero selects the latest common time.
//! Each handle releases its native resources on drop.

use std::{
    ffi::{c_char, CStr, CString},
    fmt, ptr,
    time::Duration,
};
use tf2_shm_sys as ffi;

mod reader;
mod writer;
pub use reader::*;
pub use writer::*;

// These plain output records have no pointers or ownership obligations.
pub use ffi::{
    tf2_shm_buffer_info as BufferInfo, tf2_shm_frame_stats as FrameStats,
    tf2_shm_graph_version as GraphVersion, tf2_shm_matrix as Matrix,
    tf2_shm_queue_stats as QueueStats, tf2_shm_velocity as Velocity,
    tf2_shm_writer_stats as WriterStats,
};

pub type Result<T> = std::result::Result<T, Error>;

/// Stable C status code, including codes added by newer native libraries.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Error(pub i32);
impl Error {
    pub const UNKNOWN_FRAME: Self = Self(ffi::TF2_SHM_UNKNOWN_FRAME as i32);
    pub const DISCONNECTED: Self = Self(ffi::TF2_SHM_DISCONNECTED as i32);
    pub const PAST: Self = Self(ffi::TF2_SHM_PAST as i32);
    pub const FUTURE: Self = Self(ffi::TF2_SHM_FUTURE as i32);
    pub const EMPTY: Self = Self(ffi::TF2_SHM_EMPTY as i32);
    pub const BUSY: Self = Self(ffi::TF2_SHM_BUSY as i32);
    pub const CYCLE: Self = Self(ffi::TF2_SHM_CYCLE as i32);
    pub const LISTENER_UNAVAILABLE: Self = Self(ffi::TF2_SHM_LISTENER_UNAVAILABLE as i32);
    pub const MAPPING_ERROR: Self = Self(ffi::TF2_SHM_MAPPING_ERROR as i32);
    pub const STALE_HANDLE: Self = Self(ffi::TF2_SHM_STALE_HANDLE as i32);
    pub const STOPPED: Self = Self(ffi::TF2_SHM_STOPPED as i32);
    pub const TIMEOUT: Self = Self(ffi::TF2_SHM_TIMEOUT as i32);
    pub const INVALID_ARGUMENT: Self = Self(ffi::TF2_SHM_INVALID_ARGUMENT as i32);
    pub const WAIT_ERROR: Self = Self(ffi::TF2_SHM_WAIT_ERROR as i32);
    pub const CANCELLED: Self = Self(ffi::TF2_SHM_CANCELLED as i32);
    pub const OLDER: Self = Self(ffi::TF2_SHM_OLDER as i32);
    pub const DUPLICATE: Self = Self(ffi::TF2_SHM_DUPLICATE as i32);
    pub const CONFLICT: Self = Self(ffi::TF2_SHM_CONFLICT as i32);
    pub const EXHAUSTED: Self = Self(ffi::TF2_SHM_EXHAUSTED as i32);
    pub const REGISTRY_FULL: Self = Self(ffi::TF2_SHM_REGISTRY_FULL as i32);
    pub const SHM_BUDGET_EXCEEDED: Self = Self(ffi::TF2_SHM_SHM_BUDGET_EXCEEDED as i32);
    pub const NAMESPACE_IN_USE: Self = Self(ffi::TF2_SHM_NAMESPACE_IN_USE as i32);
    pub const NO_MEMORY: Self = Self(ffi::TF2_SHM_NO_MEMORY as i32);
    pub const SYSTEM_ERROR: Self = Self(ffi::TF2_SHM_SYSTEM_ERROR as i32);
    pub const INTERNAL_ERROR: Self = Self(ffi::TF2_SHM_INTERNAL_ERROR as i32);
    pub const DELEGATED: Self = Self(ffi::TF2_SHM_DELEGATED as i32);
    pub const QUEUE_FULL: Self = Self(ffi::TF2_SHM_QUEUE_FULL as i32);
    pub const BUFFER_TOO_SMALL: Self = Self(ffi::TF2_SHM_BUFFER_TOO_SMALL as i32);
    pub const PENDING: Self = Self(ffi::TF2_SHM_PENDING as i32);
}
impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // The C library returns a static string even for unknown codes.
        let msg = unsafe { CStr::from_ptr(ffi::tf2_shm_status_string(self.0)) };
        f.write_str(&msg.to_string_lossy())
    }
}
impl std::error::Error for Error {}

fn check(code: i32) -> Result<()> {
    if code == 0 {
        Ok(())
    } else {
        Err(Error(code))
    }
}
fn output<T: Default>(call: impl FnOnce(*mut T) -> i32) -> Result<T> {
    let mut value = T::default();
    check(call(&mut value))?;
    Ok(value)
}
fn array<T: Default>(mut call: impl FnMut(*mut T, usize, *mut usize) -> i32) -> Result<Vec<T>> {
    let mut values = Vec::new();
    loop {
        let mut count = 0;
        let code = call(values.as_mut_ptr(), values.len(), &mut count);
        if code == Error::BUFFER_TOO_SMALL.0 && count > values.len() {
            values.resize_with(count, T::default);
            continue;
        }
        check(code)?;
        values.truncate(count);
        return Ok(values);
    }
}
fn nanos(duration: Duration) -> Result<i64> {
    duration
        .as_nanos()
        .try_into()
        .map_err(|_| Error::INVALID_ARGUMENT)
}

// Keep all string allocations for one FFI call alive, including nested
// arrays. Moving a CString in the outer vector never moves its bytes.
#[derive(Default)]
struct Strings(Vec<CString>);
impl Strings {
    fn add(&mut self, value: &str) -> Result<*const c_char> {
        let s = CString::new(value).map_err(|_| Error::INVALID_ARGUMENT)?;
        let p = s.as_ptr();
        self.0.push(s);
        Ok(p)
    }
    fn namespace(&mut self, ns: &Namespace) -> Result<ffi::tf2_shm_namespace_options> {
        Ok(ffi::tf2_shm_namespace_options {
            shm_namespace: self.add(&ns.name)?,
            shm_prefix: self.add(&ns.prefix)?,
            domain_id: ns.domain_id.unwrap_or_default(),
            use_domain_id: ns.domain_id.is_some().into(),
        })
    }
}
fn text(raw: &[c_char]) -> String {
    // All callers pass fixed-size, NUL-terminated native output fields.
    unsafe { CStr::from_ptr(raw.as_ptr()) }
        .to_string_lossy()
        .into_owned()
}

#[derive(Clone, Debug)]
pub struct Namespace {
    pub name: String,
    pub prefix: String,
    pub domain_id: Option<u64>,
}
impl Default for Namespace {
    fn default() -> Self {
        Self {
            name: "default".into(),
            prefix: "tf2_shm".into(),
            domain_id: None,
        }
    }
}
impl Namespace {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Self::default()
        }
    }
}

/// Translation and unit quaternion in x, y, z, w order. Defaults to identity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub timestamp_ns: i64,
    pub translation: [f64; 3],
    pub quaternion_xyzw: [f64; 4],
}
impl Default for Pose {
    fn default() -> Self {
        Self {
            timestamp_ns: 0,
            translation: [0.; 3],
            quaternion_xyzw: [0., 0., 0., 1.],
        }
    }
}
impl From<ffi::tf2_shm_pose> for Pose {
    fn from(p: ffi::tf2_shm_pose) -> Self {
        Self {
            timestamp_ns: p.timestamp_ns,
            translation: p.translation,
            quaternion_xyzw: p.quaternion_xyzw,
        }
    }
}
impl Pose {
    fn raw(&self) -> ffi::tf2_shm_pose {
        ffi::tf2_shm_pose {
            timestamp_ns: self.timestamp_ns,
            translation: self.translation,
            quaternion_xyzw: self.quaternion_xyzw,
        }
    }
    pub fn normalized(self) -> Result<Self> {
        let mut raw = self.raw();
        check(unsafe { ffi::tf2_shm_pose_normalize(&mut raw) })?;
        Ok(raw.into())
    }
    pub fn inverse(self) -> Result<Self> {
        output(|out| unsafe { ffi::tf2_shm_pose_inverse(&self.raw(), out) }).map(Into::into)
    }
    pub fn compose(self, rhs: Self) -> Result<Self> {
        output(|out| unsafe { ffi::tf2_shm_pose_compose(&self.raw(), &rhs.raw(), out) })
            .map(Into::into)
    }
    pub fn interpolate(self, rhs: Self, fraction: f64) -> Result<Self> {
        output(|out| unsafe {
            ffi::tf2_shm_pose_interpolate(&self.raw(), &rhs.raw(), fraction, out)
        })
        .map(Into::into)
    }
    pub fn apply(self, point: [f64; 3]) -> Result<[f64; 3]> {
        let mut xyz = [0.; 3];
        check(unsafe { ffi::tf2_shm_pose_apply(&self.raw(), point.as_ptr(), xyz.as_mut_ptr()) })?;
        Ok(xyz)
    }
    pub fn matrix(self) -> Result<Matrix> {
        output(|out| unsafe { ffi::tf2_shm_pose_matrix(&self.raw(), out) })
    }
}

// Each handle has exactly one owner. None of the native destructors requires
// the creating thread. Sharing requires a separate Sync guarantee.
macro_rules! handle {
    ($name:ident,$ty:ident,$destroy:ident) => {
        pub struct $name(*mut ffi::$ty);
        unsafe impl Send for $name {}
        impl Drop for $name {
            fn drop(&mut self) {
                unsafe { ffi::$destroy(self.0) }
            }
        }
    };
}
use handle;

pub fn ring_size_bytes(capacity: u32) -> Result<usize> {
    match unsafe { ffi::tf2_shm_ring_size_bytes(capacity) } {
        0 => Err(Error::INVALID_ARGUMENT),
        size => Ok(size),
    }
}
pub fn monotonic_now_ns() -> i64 {
    unsafe { ffi::tf2_shm_monotonic_now_ns() }
}
pub fn registry_abi_version() -> u32 {
    unsafe { ffi::tf2_shm_registry_abi_version() }
}
pub fn futex_waitv_supported() -> bool {
    unsafe { ffi::tf2_shm_futex_waitv_supported() != 0 }
}
