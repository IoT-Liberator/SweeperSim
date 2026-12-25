// SPDX-License-Identifier: Apache-2.0
//! The C interface of the desktop apps: the robots (`catalog`), a run through
//! five functions (`session`, documented in `session.h`), the soft bodies of a
//! scene before its run (`soft_preview`) and the presentation state the apps
//! share (`view`).

mod catalog;
mod session;
mod soft_preview;
pub(crate) mod view;
