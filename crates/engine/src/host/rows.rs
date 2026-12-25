// SPDX-License-Identifier: Apache-2.0
//! The typed rows a desktop app draws from, made of one session's events.
//! Their layouts are documented in `abi/session.h`.

use super::trail::{Point, Trail};
use crate::session::*;
use std::{collections::VecDeque, mem::{offset_of, size_of}, num::NonZeroUsize};

/// Poses held for a reader that lags; the oldest go first.
const POSES_HELD: usize = 1 << 16;
/// The most points a trail has.
pub const TRAIL_POINTS: usize = super::trail::LIMIT;

/// Where the robot's axle middle truly is, in the scene's metres and radians.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PoseRow {
    /// Virtual time, in nanoseconds.
    pub ns: u64,
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

const _: () = assert!(size_of::<PoseRow>() == 32 && size_of::<Point>() == 16);
const _: () = assert!(offset_of!(PoseRow, x) == 8 && offset_of!(PoseRow, y) == 16 && offset_of!(PoseRow, yaw) == 24);

#[derive(Default)]
pub(super) struct Rows {
    /// The next event to look at.
    next: u64,
    poses: VecDeque<PoseRow>,
    /// How many poses the reader has taken.
    taken: u64,
    trail: Trail,
    /// Counts the changes of the trail.
    revision: u64,
}

impl Rows {
    /// Take in what the session has published since the last call. A session
    /// that has been destroyed publishes nothing.
    pub(super) fn pull(&mut self, session: &dyn Session) {
        let Ok(info) = session.info() else { return };
        loop {
            let query = EventQuery {
                since: Some(Cursor { session: info.key, next: self.next }),
                from: None,
                before: None,
                filter: EventFilter::default(),
                limit: NonZeroUsize::new(4096).expect("not zero"),
                max_bytes: NonZeroUsize::new(1 << 22).expect("not zero"),
            };
            let Ok(page) = session.events(info.key, query) else { return };
            for entry in page.items {
                if let Event::Truth(truth) = entry.event {
                    self.pose(&truth);
                }
            }
            self.next = page.next.next;
            if !page.more {
                return;
            }
        }
    }

    fn pose(&mut self, truth: &GroundTruth) {
        let [x, y, _] = truth.pose.position_m;
        if self.poses.len() == POSES_HELD {
            self.poses.pop_front();
        }
        self.poses.push_back(PoseRow { ns: truth.at.0, x, y, yaw: truth.pose.rpy_rad[2] });
        if self.trail.push([x, y]) {
            self.revision += 1;
        }
    }

    /// `None` for a cursor that is not the reader's.
    pub(super) fn poses(&mut self, after: u64, out: &mut [PoseRow]) -> Option<usize> {
        if after != self.taken {
            return None;
        }
        let count = self.poses.len().min(out.len());
        for (to, from) in out.iter_mut().zip(self.poses.drain(..count)) {
            *to = from;
        }
        self.taken += count as u64;
        Some(count)
    }

    /// The whole trail and its revision, if it changed after `after`.
    pub(super) fn trail(&self, after: u64) -> Option<(u64, &[Point])> {
        (self.revision != after).then(|| (self.revision, self.trail.points.as_slice()))
    }
}
