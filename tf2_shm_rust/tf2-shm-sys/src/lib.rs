// SPDX-License-Identifier: Apache-2.0
//! Raw C bindings. Prefer the safe `tf2-shm` crate.
#![allow(non_camel_case_types, non_upper_case_globals, non_snake_case)]
include!(concat!(env!("OUT_DIR"), "/bindings.rs"));
