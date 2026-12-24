// SPDX-License-Identifier: Apache-2.0
//! The S50's wiring: which pins and registers of its STM32F103 become the
//! values the parts take, and where the values the parts return arrive.

/// The 12-bit reading of a signal at `share` of the converter's full scale.
pub(crate) fn code(share: f64) -> u16 {
    (share * 4096.).round().clamp(0., 4095.) as u16
}

pub(crate) mod circuits;
pub(crate) mod encoders;
pub(crate) mod floor;
mod imu;
pub(crate) mod lamps;
pub(crate) mod motors;
pub(crate) mod pinout;
pub(crate) mod power;
pub(crate) mod switches;
pub(crate) mod view;
pub mod wall;
