// SPDX-License-Identifier: Apache-2.0
//! What a window has to draw again: nothing while nothing changed, the scene at
//! once when the run moves, and everything beside it ten times a second.
use crate::{reference::Reference, Session};
use std::{
    collections::BTreeMap,
    mem::discriminant,
    time::{Duration, Instant},
};

/// How often numbers and the drawings beside the scene follow a run.
pub const NUMBERS: Duration = Duration::from_millis(100);

/// What of a session reaches the screen: equal while none of it changed.
#[derive(Clone, PartialEq)]
pub struct Shown {
    epoch: u32,
    ticks: u64,
    pose: [u64; 3],
    motion: u64,
    map: (u64, u32, u64),
    brush: u64,
    /// Lines the two consoles have been given.
    printed: u64,
    counts: [u64; 13],
    last_event: Option<u64>,
    scans: u64,
    trail: (usize, Option<(u64, u64)>),
    core: BTreeMap<String, String>,
    error: String,
    reference: std::mem::Discriminant<Reference>,
    electrical: (u32, u64),
    bench: (usize, bool),
    gaps: usize,
}

impl Shown {
    pub fn of(s: &Session) -> Self {
        Self {
            epoch: s.live.epoch,
            ticks: s.live.ticks,
            pose: [s.live.x, s.live.y, s.live.yaw].map(f64::to_bits),
            motion: s.view.motion.sequence,
            map: (
                s.view.map.revision,
                s.view.map.points,
                s.view.rooms.revision,
            ),
            brush: s.view.stats.brush_seconds.to_bits(),
            printed: s.printed,
            counts: s.counts,
            last_event: s.events.back().map(|e| e.0),
            scans: s.scans,
            trail: (
                s.trail.len(),
                s.trail.back().map(|p| (p.0.to_bits(), p.1.to_bits())),
            ),
            core: s.core.clone(),
            error: s.error.clone(),
            reference: discriminant(&s.reference),
            electrical: (s.view.electrical.count, s.view.electrical.tick),
            bench: (s.pending, s.until.is_some()),
            gaps: s.gaps.len(),
        }
    }
}

/// What is to be drawn after a poll.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Due {
    /// The scene and the 3D view.
    pub scene: bool,
    /// Numbers, consoles and the other drawings.
    pub rest: bool,
}

/// `C` is what the reader chose, drawn at once when it changes; `R` what the
/// run brought.
pub struct Pace<C, R = Option<Shown>> {
    last: Option<(C, R)>,
    /// The run moved since the rest was drawn.
    behind: bool,
    drawn: Option<Instant>,
}

impl<C, R> Default for Pace<C, R> {
    fn default() -> Self {
        Self {
            last: None,
            behind: false,
            drawn: None,
        }
    }
}

impl<C: PartialEq, R: PartialEq> Pace<C, R> {
    pub fn due(&mut self, choices: C, run: R, now: Instant) -> Due {
        let (chosen, moved) = match &self.last {
            Some((c, r)) => (*c != choices, *r != run),
            None => (true, true),
        };
        self.last = Some((choices, run));
        self.behind |= moved;
        let waited = self.drawn.is_none_or(|at| now - at >= NUMBERS);
        let rest = chosen || self.behind && waited;
        if rest {
            self.behind = false;
            self.drawn = Some(now);
        }
        Due {
            scene: chosen || moved,
            rest,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALL: Due = Due {
        scene: true,
        rest: true,
    };
    const NOTHING: Due = Due {
        scene: false,
        rest: false,
    };

    #[test]
    fn nothing_is_drawn_while_nothing_changes() {
        let start = Instant::now();
        let mut pace = Pace::<u32, u32>::default();
        assert_eq!(pace.due(1, 1, start), ALL);
        for ms in [16, 100, 5000] {
            assert_eq!(pace.due(1, 1, start + Duration::from_millis(ms)), NOTHING);
        }
    }

    #[test]
    fn a_running_scene_is_drawn_each_time_and_the_rest_ten_times_a_second() {
        let start = Instant::now();
        let mut pace = Pace::<u32, u64>::default();
        pace.due(1, 0, start);
        let mut rest = 0;
        for frame in 1..=60 {
            let due = pace.due(1, frame, start + Duration::from_millis(frame * 16));
            assert!(due.scene);
            rest += u32::from(due.rest);
        }
        assert_eq!(rest, 8, "a frame of 16 ms in every seventh");
        // What the last frames brought is drawn once the run stands.
        let later = start + Duration::from_secs(2);
        assert!(pace.due(1, 60, later).rest);
        assert_eq!(pace.due(1, 60, later + NUMBERS), NOTHING);
    }

    #[test]
    fn a_choice_is_drawn_at_once() {
        let start = Instant::now();
        let mut pace = Pace::<u32, u32>::default();
        pace.due(1, 1, start);
        assert_eq!(pace.due(2, 1, start + Duration::from_millis(1)), ALL);
    }
}
