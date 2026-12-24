// SPDX-License-Identifier: Apache-2.0
//! The C interface of the desktop apps: the robots (`catalog`), a run through
//! five functions (`session`, documented in `session.h`), the run functions of
//! the apps that still use them (`native`) and the presentation state they
//! share (`view`).

mod catalog;
pub(crate) mod native;
mod session;
mod view;
