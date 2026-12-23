// SPDX-License-Identifier: Apache-2.0
//! Desktop in-process runtime. Keep the bench and AP implementation shared
//! with the command-line executable, including their crate-root imports.
#![cfg(any(target_os = "macos", target_os = "linux", windows))]
#![allow(dead_code)]

include!("main.rs");

mod view;

