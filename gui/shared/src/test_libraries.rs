// SPDX-License-Identifier: Apache-2.0
//! The libraries the tests run. Cargo builds them as this crate's dev
//! dependencies, but not where an app looks for its examples.
use std::path::PathBuf;

#[path = "../../../crates/engine/tests/common/files.rs"]
#[allow(dead_code)]
mod files;

pub(crate) fn built(name: &str) -> PathBuf {
    files::built(&files::build_dir(), name)
}
