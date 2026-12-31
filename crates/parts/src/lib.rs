// SPDX-License-Identifier: MIT OR Apache-2.0
//! Parts that a robot's board is wired to. They take and return physical
//! values and have no pins: whoever emulates the chip converts.

pub mod bmi160;
mod bq24773;
mod camsense_x2;
mod hym8563;
mod icm43600;
mod pulses;
pub mod qmc;
mod reflective;
mod sgm48752;
mod vl6180;

pub use bmi160::Bmi160;
pub use bq24773::{Bq24773, Limits};
pub use camsense_x2::CamsenseX2;
pub use hym8563::Hym8563;
pub use icm43600::Icm43600;
pub use pulses::Pulses;
pub use qmc::Qmc;
pub use reflective::Reflective;
pub use sgm48752::Sgm48752;
pub use vl6180::Vl6180;

/// The quantities of a part that have points, `NAME.quantity`, in the order
/// their point numbers follow.
pub fn quantities(part: &str) -> &'static [&'static str] {
    match part {
        "icm43600" => &["accel", "gyro", "latency"],
        "vl6180" => &["range"],
        "sgm48752" => &["in0", "in1", "in2", "in3", "in4", "in5", "in6", "in7"],
        "reflective" => &["reflection"],
        "camsense_x2" => &["ranges"],
        "pulses" => &["rate"],
        _ => &[],
    }
}
