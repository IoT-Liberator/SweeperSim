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

/// What a click changes and a window shows at once, however lately it drew its
/// numbers: whether the run goes on, waits or is over, where a waiting run has
/// come, what a hand has put on the robot, and what went wrong.
#[derive(Clone, Default, PartialEq)]
pub struct Stands {
    running: bool,
    paused: bool,
    status: Option<i32>,
    at: u64,
    fitted: [bool; 3],
    error: String,
}

impl Stands {
    pub fn of(s: &Session) -> Self {
        Self {
            running: s.running(),
            paused: s.paused,
            status: s.status,
            at: if s.paused { s.ticks() } else { 0 },
            fitted: s.fitted(),
            error: s.error.clone(),
        }
    }
}

/// What of a session reaches the screen: equal while none of it changed.
#[derive(Clone, PartialEq)]
pub struct Shown {
    ticks: u64,
    pose: [u64; 3],
    motion: u64,
    map: u64,
    brush: [u64; 2],
    /// Lines the two consoles have been given.
    consoles: u64,
    counts: [u64; 13],
    last_event: Option<u64>,
    rays: (usize, Option<u64>),
    cloud: (u64, usize),
    trail: (usize, Option<(u64, u64)>),
    core: BTreeMap<String, String>,
    error: String,
    reference: std::mem::Discriminant<Reference>,
    electrical: (u32, u64),
    bench: (bool, bool),
    gaps: usize,
}

impl Shown {
    pub fn of(s: &Session) -> Self {
        Self {
            ticks: s.ticks(),
            pose: s.live.pose.map(f64::to_bits),
            motion: s.motion.latest.sequence,
            map: s.map.revision,
            brush: s.motion.stats().brush_seconds.map(f64::to_bits),
            consoles: s.consoles.revision,
            counts: s.transfers.counts,
            last_event: s.transfers.events.back().map(|e| e.0),
            rays: (s.rays.len(), s.rays.iter().map(|ray| ray.ns).max()),
            cloud: (s.cloud.points.began, s.cloud.points.len()),
            trail: (
                s.trail.len(),
                s.trail.last().map(|p| (p[0].to_bits(), p[1].to_bits())),
            ),
            core: s.core.clone(),
            error: s.error.clone(),
            reference: discriminant(&s.reference),
            electrical: (s.power.latest.count, s.power.latest.tick),
            bench: (s.stepping, s.awaiting),
            gaps: s.transfers.gaps.len(),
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
