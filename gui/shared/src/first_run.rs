// SPDX-License-Identifier: Apache-2.0
//! What the scene says before the first run ever: which key to press. It goes
//! once A was pressed or a robot has moved, and an app remembers that for good.
use crate::parts::PanelKey;
use crate::strings as s;
use crate::Session;

/// How far, in metres, a robot is from where its trail began once it has moved:
/// more than the settling of one that stands.
const MOVED: f64 = 0.05;

fn moved(trail: &[[f64; 2]]) -> bool {
    trail.first().is_some_and(|from| {
        trail
            .iter()
            .any(|at| (at[0] - from[0]).hypot(at[1] - from[1]) > MOVED)
    })
}

impl Session {
    /// A was pressed in this run, or its robot has moved.
    pub fn ends_first_run(&self) -> bool {
        self.start_pressed || moved(&self.trail)
    }

    /// The words over the scene. None once `used`, which is what the app
    /// remembers, for a robot without a start key, and while a run takes no key.
    pub fn first_run_hint(&self, used: bool) -> Option<String> {
        let start = PanelKey::Start;
        let offered = self.parts.keys[start as usize] && !self.config.bench() && self.keys_act();
        (offered && !used && !self.ends_first_run())
            .then(|| s::scene_first_run(&start.letter().to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_robot_that_settles_has_not_moved() {
        assert!(!moved(&[]));
        assert!(!moved(&[[1., 1.]]));
        assert!(!moved(&[[1., 1.], [1.02, 1.01]]));
        assert!(moved(&[[1., 1.], [1.2, 1.], [1., 1.]]));
    }
}
