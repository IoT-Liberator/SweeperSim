// SPDX-License-Identifier: Apache-2.0
//! The texts of `gui/strings`, one function each, written by build.rs.
#![allow(dead_code, clippy::all)]
include!(concat!(env!("OUT_DIR"), "/strings.rs"));
