// SPDX-License-Identifier: Apache-2.0
//! The C interface of the desktop apps: the robots (`catalog`), a run through
//! five functions (`session`, documented in `session.h`), the soft bodies of a
//! scene before its run (`soft_preview`) and the presentation state the apps
//! share (`view`).

mod asked;
mod catalog;
mod session;
mod soft_preview;
pub(crate) mod view;

use std::ffi::{c_int, c_void};

/// The callback that takes text or bytes out of the engine: `sweepersim_write`
/// of `session.h`.
type WriteFn = unsafe extern "C" fn(*mut c_void, *const u8, usize);

/// The status codes of the calls that answer through a [`WriteFn`].
const OK: c_int = 0;
const FAILED: c_int = 1;
const PANIC: c_int = -1;
