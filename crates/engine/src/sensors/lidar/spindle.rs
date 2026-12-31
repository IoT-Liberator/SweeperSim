// SPDX-License-Identifier: Apache-2.0
//! The motor that turns a scanner's table: its speed follows the share of time
//! its drive is high. Time is counted as the emulated R16 counts it.

use crate::processor::allwinner_r16::HZ;

/// Turntable speed the ray source in `lidar` sweeps at.
pub(crate) const LDS_NOMINAL_RPM: f64 = 300.0;

// The motor constants are estimates, not measurements of the S50 part. They
// are chosen so that the kernel's regulator, which may hold PH0 high for 40 %
// to 99 % of the period, finds 300 rpm inside that range.
/// Share of the period PH0 must be high before the table turns at all.
pub(crate) const LDS_STALL_DRIVE: f64 = 0.25;

/// Steady speed per unit of drive above the stall share: 300 rpm at 70 %.
pub(crate) const LDS_RPM_PER_DRIVE: f64 = LDS_NOMINAL_RPM / (0.70 - LDS_STALL_DRIVE);

/// Time constant of the table and its belt, in seconds.
pub(crate) const LDS_SPIN_SECONDS: f64 = 0.8;

/// Below this speed the scanner sends nothing.
pub(crate) const LDS_DATA_RPM: f64 = 60.0;

/// Within this share of the nominal speed every slot of the sweep is sent.
pub(crate) const LDS_LOCK: f64 = 0.02;

/// The scanner's turntable. The S50's Linux drives its motor through PWM0 on
/// PH0 and regulates it from the speed stamped into every frame, so the stamp has to
/// follow the drive or the regulator never settles.
pub(crate) struct Spindle {
    pub(crate) rpm: f64,
    /// PH0 carried the PWM signal at the last update.
    pub(crate) driven: bool,
    pub(crate) drive: f64,
    /// Frame slots (4 degrees) turned since the last frame went out.
    pub(crate) turned: f64,
    pub(crate) at: u64,
}

impl Spindle {
    pub(crate) fn new() -> Self {
        Self {
            rpm: 0.0,
            driven: false,
            drive: 0.0,
            turned: 0.0,
            at: 0,
        }
    }

    /// Moves the table to `now`. The drive seen at the last update held until
    /// now; `drive`, the share of the period PH0 is high, holds from here on.
    pub(crate) fn advance(&mut self, now: u64, drive: Option<f64>) {
        let elapsed = now.saturating_sub(self.at) as f64 / HZ as f64;
        let goal = (self.drive - LDS_STALL_DRIVE).max(0.0) * LDS_RPM_PER_DRIVE;
        self.rpm = goal + (self.rpm - goal) * (-elapsed / LDS_SPIN_SECONDS).exp();
        if goal == 0.0 && self.rpm < 1.0 {
            self.rpm = 0.0;
        }
        self.at = now;
        self.driven = drive.is_some();
        self.drive = drive.unwrap_or(0.0);
    }

    pub(crate) fn scanning(&self) -> bool {
        self.rpm >= LDS_DATA_RPM
    }

    /// One slot of the reference sweep went by. True when the table reached
    /// its next frame in that time; a slower table sends fewer frames. Only
    /// for a ray source that always sweeps at the nominal rate, that is, one
    /// that was never given the table (see `Scene::tabled`).
    pub(crate) fn frame_due(&mut self) -> bool {
        let share = self.rpm / LDS_NOMINAL_RPM;
        if (share - 1.0).abs() <= LDS_LOCK {
            self.turned = 0.0;
            return true;
        }
        self.turned += share;
        if self.turned < 1.0 {
            return false;
        }
        // The ray source cannot supply more than its own sweep.
        self.turned = (self.turned - 1.0).min(1.0);
        true
    }
}
