// SPDX-License-Identifier: Apache-2.0
//! The trace of the duty applied to each physics span.

use super::*;

/// The opt-in trace of the duty per physics span (`--trace-duty`), one line each:
///
/// `S start al ar x y yaw n ml mr [volts]`: the span that starts at tick `start`
/// was integrated with the duties `al ar` (left, right), left the axle at
/// `x y` (m) and `yaw` (rad) in the robot's frame, and the sampled duty
/// changed `n` times inside it, with the time-weighted means `ml mr` over
/// it (the duty the span after it is integrated with). Lines of a span with duty 0 0, no change inside, means 0 0 and a
/// pose equal to the last printed one are left out; the header says so.
pub(super) struct DutyTrace {
    /// Where the lines go: stderr, each line in one write, unless the owner
    /// of the bench gives another sink. Benches that trace at the same time
    /// in one process (the CLI runs one) write unmarked lines to the same
    /// stderr; an owner that runs several gives each its own sink.
    pub(super) out: Box<dyn std::io::Write + Send>,
    pub(super) started: bool,
    /// The span integrated at the previous boundary, not yet printed: its
    /// changes and means are known at the next one.
    pub(super) pending: Option<(u64, [f64; 2], [f64; 3], Option<f64>)>,
    pub(super) last_enabled: Option<bool>,
    pub(super) last_pose: Option<String>,
}

/// The pose as the trace prints it: x and y to the micrometre, yaw to
/// 10 nrad. The settling of a robot at rest moves the last digits of the
/// double around.
pub(crate) fn pose_text(pose: [f64; 3]) -> String {
    let fixed = |v: f64, scale: f64| (v * scale).round() as i64 as f64 / scale;
    format!("{:.6} {:.6} {:.8}", fixed(pose[0], 1e6), fixed(pose[1], 1e6), fixed(pose[2], 1e8))
}

impl Default for DutyTrace {
    fn default() -> Self {
        Self {
            out: Box::new(std::io::stderr()),
            started: false,
            pending: None,
            last_pose: None,
            last_enabled: None,
        }
    }
}

impl DutyTrace {
    pub(super) fn first(&mut self, now: u64) {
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
    }

    /// Print the pending span with what the window that just closed held.
    pub(super) fn close(&mut self, changes: u32, mean: [f64; 2]) {
        let Some((start, duty, pose, supply_v)) = self.pending.take() else { return };
        let at = pose_text(pose);
        let quiet = duty == [0.0; 2] && mean == [0.0; 2] && changes == 0;
        let enabled = supply_v.map(|v| v > 0.);
        if quiet && self.last_enabled == enabled && self.last_pose.as_deref() == Some(&at) {
            return;
        }
        // `+ 0.0` turns a negative zero, a reversed bridge at no duty, into 0.
        let [d0, d1, m0, m1] = [duty[0], duty[1], mean[0], mean[1]].map(|v| v + 0.0);
        let volts = supply_v.map_or_else(String::new, |v| format!(" {v}"));
        let _ = writeln!(self.out, "S {start} {d0} {d1} {at} {changes} {m0} {m1}{volts}");
        self.last_enabled = enabled;
        self.last_pose = Some(at);
    }
}
