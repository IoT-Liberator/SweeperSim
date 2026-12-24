// SPDX-License-Identifier: Apache-2.0
//! Parts that a robot's board is wired to. They take and return physical
//! values and have no pins: whoever emulates the chip converts.

mod camsense_x2;
mod circuit;
mod icm43600;
mod pulses;
mod reflective;
mod sgm48752;
mod vl6180;

pub use camsense_x2::CamsenseX2;
pub use circuit::Circuit;
pub use icm43600::Icm43600;
pub use pulses::Pulses;
pub use reflective::Reflective;
pub use sgm48752::Sgm48752;
pub use vl6180::Vl6180;
