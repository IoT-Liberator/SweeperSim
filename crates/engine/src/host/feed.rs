// SPDX-License-Identifier: Apache-2.0
//! The rows made of a session's events. Each history reads the events with a
//! cursor of its own, when it is asked for: nothing is made of a kind nobody
//! reads, and no run waits for a reader.

use super::{history::{History, Taken}, latest::Latest, store::EventStore, trail::Trail, PoseRow};
use crate::session::{Event, EventEntry};
use std::sync::Mutex;

/// Poses held for a reader that lags.
const POSES_HELD: usize = 1 << 16;

/// Give `take` the events from `next` on, and count in `lost` those the
/// session no longer holds.
fn pull(store: &Mutex<EventStore>, next: &mut u64, lost: impl FnOnce(u64), take: impl FnMut(&EventEntry)) {
    let store = store.lock().unwrap_or_else(|e| e.into_inner());
    let skipped;
    (*next, skipped) = store.visit(*next, take);
    if skipped > 0 {
        // Told after the rows that could still be made, which are newer.
        lost(skipped);
    }
}

/// Where the robot has been.
struct Track {
    next: u64,
    poses: History<PoseRow>,
    trail: Latest<Trail>,
}

pub(super) struct Feed {
    track: Track,
}

impl Default for Feed {
    fn default() -> Self {
        Self { track: Track { next: 0, poses: History::new(POSES_HELD), trail: Latest::default() } }
    }
}

impl Track {
    fn pull(&mut self, store: &Mutex<EventStore>) {
        let Self { next, poses, trail } = self;
        let mut made = Vec::new();
        let mut gone = 0;
        pull(store, next, |skipped| gone = skipped, |entry| {
            if let Event::Truth(truth) = &entry.event {
                let [x, y, _] = truth.pose.position_m;
                made.push(PoseRow { ns: truth.at.0, x, y, yaw: truth.pose.rpy_rad[2] });
            }
        });
        if gone > 0 {
            poses.lose(gone);
        }
        for row in made {
            poses.push(row);
            trail.update(|trail| trail.push([row.x, row.y]));
        }
    }
}

impl Feed {
    pub(super) fn poses(&mut self, store: &Mutex<EventStore>, after: u64, out: &mut [PoseRow]) -> Option<Taken> {
        self.track.pull(store);
        self.track.poses.read(after, out)
    }

    pub(super) fn trail(&mut self, store: &Mutex<EventStore>, after: u64) -> Option<(u64, &[[f64; 2]])> {
        self.track.pull(store);
        self.track.trail.since(after).map(|(revision, trail)| (revision, trail.points.as_slice()))
    }
}
