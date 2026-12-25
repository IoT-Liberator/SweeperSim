// SPDX-License-Identifier: Apache-2.0
//! The C interface of the desktop apps: the robots (`catalog`), a run through
//! five functions (`session`, documented in `session.h`), the macOS app's
//! readers of what a run publishes (`readers`) and the presentation state the
//! apps share (`view`).

mod catalog;
mod readers;
mod session;
pub(crate) mod view;
