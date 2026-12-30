// SPDX-License-Identifier: Apache-2.0
//! The speed of a run: whether it can be chosen, and what its label shows of
//! the one asked for and the one the engine says it reaches.
use crate::{choices, strings as s};
use sweepersim_engine::session::Controls;

/// Where the run takes no speed: the place of 1× in the speed list, to set it
/// to, and the words that say why.
pub fn fixed_speed(controls: Controls) -> Option<(usize, String)> {
    (!controls.pace).then(|| (choices::real_time(), s::run_fixed_speed()))
}

/// The speed a label shows: the one reached when it falls short of `asked`,
/// else `asked`. Nothing asked is as fast as it goes: the one reached.
pub fn shown(asked: f64, reached: f64) -> f64 {
    // Less than a twentieth short is the measure's own error.
    if asked > 0. && reached >= asked * 0.95 {
        asked
    } else {
        reached
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_label_shows_the_speed_reached_only_when_it_falls_short() {
        assert!((shown(4., 1.2) - 1.2).abs() < 1e-9);
        assert!((shown(1., 0.99) - 1.).abs() < 1e-9);
        assert!((shown(0., 7.5) - 7.5).abs() < 1e-9, "as fast as it goes");
    }
}
