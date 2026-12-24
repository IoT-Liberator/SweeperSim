// SPDX-License-Identifier: Apache-2.0
//! The decimals a measured value is shown with, one function for each unit the
//! apps show it in. `gui/SwiftUI/session/Units.swift` has the same ones.
use std::f64::consts::PI;

pub fn metres(m: f64) -> String {
    format!("{m:.2}")
}
pub fn degrees(radians: f64) -> String {
    format!("{:.1}", radians * 180. / PI)
}
pub fn millimetres_per_second(metres_per_second: f64) -> String {
    format!("{:.0}", metres_per_second * 1000.)
}
pub fn radians_per_second(rate: f64) -> String {
    format!("{rate:.2}")
}
/// A PWM duty from 0 to 1.
pub fn percent(duty: f64) -> String {
    format!("{:.1}", duty * 100.)
}
pub fn rpm(turns: f64) -> String {
    format!("{turns:.0}")
}
pub fn millimetres(mm: f64) -> String {
    format!("{mm:.2}")
}
