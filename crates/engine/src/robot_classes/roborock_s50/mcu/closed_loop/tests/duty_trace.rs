// SPDX-License-Identifier: Apache-2.0
//! Writes what a bench's body was given at each span, as the replay
//! (`physics/duty_replay.rs`) reads it, one line each:
//!
//! `S start al ar x y yaw n ml mr [volts]`: the span that starts at tick `start`
//! was integrated with the duties `al ar` (left, right), left the axle at
//! `x y` (m) and `yaw` (rad) in the robot's frame, and the sampled duty
//! changed `n` times inside it, with the time-weighted means `ml mr` over
//! it (the duty the span after it is integrated with). Lines of a span with duty 0 0, no change inside, means 0 0 and a
//! pose equal to the last printed one are left out; the header says so.

use super::Sink;
use crate::{physics, physics::duty_replay::pose_text, world::SpanWatch};
use std::io::Write as _;

pub(super) struct DutyTrace {
    out: Sink,
    started: bool,
    /// The span integrated at the previous boundary, not yet printed: its
    /// changes and means are known at the next one.
    pending: Option<(u64, [f64; 2], [f64; 3], Option<f64>)>,
    last_enabled: Option<bool>,
    last_pose: Option<String>,
}

impl DutyTrace {
    pub(super) fn new(out: Sink) -> Self {
        Self {
            out,
            started: false,
            pending: None,
            last_enabled: None,
            last_pose: None,
        }
    }
}

impl SpanWatch for DutyTrace {
    /// Print the pending span with what the window that just closed held.
    fn boundary(&mut self, now: u64, changes: u32, mean: [f64; 2]) {
        if !self.started {
            self.started = true;
            let _ = writeln!(
                self.out,
                "DUTY_TRACE v1 span={} fields=S,start,left,right,x,y,yaw,changes,mean_left,mean_right[,volts] \
                 elided=spans with duty 0 0, no change inside, mean 0 0 and pose equal to the last printed (x y to 1 um, yaw to 10 nrad)",
                physics::SPAN
            );
            let _ = writeln!(self.out, "DUTY_FIRST tick={now}");
        }
        let Some((start, duty, pose, supply_v)) = self.pending.take() else {
            return;
        };
        let at = pose_text(pose);
        let quiet = duty == [0.0; 2] && mean == [0.0; 2] && changes == 0;
        let enabled = supply_v.map(|v| v > 0.);
        if quiet && self.last_enabled == enabled && self.last_pose.as_deref() == Some(&at) {
            return;
        }
        // `+ 0.0` turns a negative zero, a reversed bridge at no duty, into 0.
        let [d0, d1, m0, m1] = [duty[0], duty[1], mean[0], mean[1]].map(|v| v + 0.0);
        let volts = supply_v.map_or_else(String::new, |v| format!(" {v}"));
        let _ = writeln!(
            self.out,
            "S {start} {d0} {d1} {at} {changes} {m0} {m1}{volts}"
        );
        self.last_enabled = enabled;
        self.last_pose = Some(at);
    }

    fn span(&mut self, now: u64, duty: [f64; 2], pose: [f64; 3], supply_v: Option<f64>) {
        self.pending = Some((now, duty, pose, supply_v));
    }
}
