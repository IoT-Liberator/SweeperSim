// SPDX-License-Identifier: Apache-2.0
//! Parts that a robot's board is wired to. They take and return physical
//! values and have no pins: whoever emulates the chip converts.

mod pulses;
mod reflective;

pub use pulses::Pulses;
pub use reflective::Reflective;
