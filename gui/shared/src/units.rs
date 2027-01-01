// SPDX-License-Identifier: Apache-2.0
//! The decimals a measured value is shown with, one function for each unit the
//! apps show it in. `gui/SwiftUI/session/Units.swift` has the ones the Mac app
//! still formats itself.
use std::f64::consts::PI;

/// A figure of a description: six significant digits, no trailing zeros.
pub fn figure(value: f64) -> String {
    let scale = 10f64.powi(5 - value.abs().max(1e-9).log10().floor() as i32);
    ((value * scale).round() / scale).to_string()
}
pub fn metres(m: f64) -> String {
    format!("{m:.2}")
}
/// An angle, within half a turn either way.
pub fn degrees(radians: f64) -> String {
    fixed(half_turn(radians * 180. / PI), 1)
}
/// An angle of `turned` degrees, within half a turn either way.
pub(crate) fn half_turn(turned: f64) -> f64 {
    turned - 360. * ((turned - 180.) / 360.).ceil()
}
/// A run's time as minutes, seconds and milliseconds.
pub fn clock(seconds: f64) -> String {
    let ms = (seconds * 1000.).round() as u64;
    format!("{:02}:{:02}.{:03}", ms / 60_000, ms / 1000 % 60, ms % 1000)
}
pub fn millimetres_per_second(metres_per_second: f64) -> String {
    fixed(metres_per_second * 1000., 0)
}
/// As [`millimetres_per_second`], with the sign told either way.
pub fn signed_millimetres_per_second(metres_per_second: f64) -> String {
    let text = fixed(metres_per_second * 1000., 0);
    if text.starts_with('-') {
        text
    } else {
        format!("+{text}")
    }
}
pub fn radians_per_second(rate: f64) -> String {
    fixed(rate, 2)
}
/// `value` to so many places, and no minus before a zero.
pub fn fixed(value: f64, places: usize) -> String {
    let text = format!("{value:.places$}");
    match text.strip_prefix('-') {
        Some(rest) if rest.bytes().all(|b| b == b'0' || b == b'.') => rest.to_owned(),
        _ => text,
    }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn angles_stay_within_a_turn_and_zero_has_no_minus() {
        assert_eq!(figure(0.035 * 1000.), "35");
        assert_eq!(figure(1.25), "1.25");
        assert_eq!(degrees(3. * PI / 2.), "-90.0");
        assert_eq!(degrees(-PI), "180.0");
        assert_eq!(degrees(4. * PI + PI / 6.), "30.0");
        assert_eq!(millimetres_per_second(-0.0001), "0");
        assert_eq!(radians_per_second(-0.001), "0.00");
        assert_eq!(millimetres_per_second(-0.012), "-12");
    }
}
