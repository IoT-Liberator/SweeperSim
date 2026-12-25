// SPDX-License-Identifier: Apache-2.0
//! The speed the label of a run shows, of the one asked for and the one the
//! engine says it reaches.

/// The speed reached when it falls short of `asked`, else `asked`.
pub(crate) fn shown(asked: f64, reached: Option<f64>) -> f64 {
    match reached {
        // Less than that is the measure's own error.
        Some(reached) if reached < asked * 0.95 => reached,
        _ => asked,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_label_shows_the_speed_reached_only_when_it_falls_short() {
        assert!((shown(4., None) - 4.).abs() < 1e-9);
        assert!((shown(4., Some(1.2)) - 1.2).abs() < 1e-9);
        assert!((shown(1., Some(0.99)) - 1.).abs() < 1e-9);
    }
}
