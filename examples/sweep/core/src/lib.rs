// SPDX-License-Identifier: Apache-2.0
//! Portable sweeping-robot core. `no_std`, no clock, no I/O, no allocation.
//!
//! Two halves that share nothing but the messages of [`proto`]:
//! [`Mcu`] owns the motors, the floor and contact sensors, the buttons and the
//! charger; [`Ap`] owns the lidar and decides where to go. The platform calls
//! both once per millisecond and carries those bytes between them.
#![cfg_attr(not(test), no_std)]

#[cfg(any(test, feature = "alloc"))]
extern crate alloc;

pub mod dock;
pub mod geom;
pub mod io;
pub mod map;
pub mod mcu;
pub mod nav;
pub mod plan;
pub mod proto;
pub mod robot;
pub mod slam;

pub use io::*;
pub use mcu::Mcu;
pub use nav::Ap;
pub use robot::{Body, Pack, Wheel};
