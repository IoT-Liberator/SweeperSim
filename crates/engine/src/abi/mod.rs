// SPDX-License-Identifier: Apache-2.0
//! The C interface of the desktop apps: the robots (`catalog`), a run through
//! five functions (`session`, documented in `session.h`), the readers of what
//! a run publishes (`native`, with the board's command line) and the
//! presentation state the apps share (`view`).

mod catalog;
pub(crate) mod native;
mod session;
pub(crate) mod view;
