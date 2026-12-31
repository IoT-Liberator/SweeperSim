// SPDX-License-Identifier: Apache-2.0
//! What the Linux half takes from a report of the motion half, and what it has
//! to say to that half for the next one.

use super::*;
use sweepersim_error::Error;

impl LinuxHalf {
    /// The bytes and levels to the MCU that the AP has written and the MCU has
    /// not been given, for an interval that begins at `from`.
    pub(crate) fn take_written(&mut self, from: u64) -> ApInputs {
        self.ap_link.take(from)
    }

    /// Something the AP wrote waits for the MCU.
    pub(crate) fn written(&self) -> bool {
        !self.ap_link.is_empty()
    }

    /// Among what waits is a change of a level, not only bytes.
    pub(crate) fn written_edges(&self) -> bool {
        self.ap_link.has_edges()
    }

    /// So many of the AP's bytes have gone to the MCU.
    pub(crate) fn count_sent(&mut self, bytes: u64) {
        self.link.tx += bytes;
    }

    /// The AP tick the MCU has been run to; `None` until the link opens.
    pub(crate) fn mcu_at(&self) -> Option<u64> {
        self.link.last
    }

    pub(crate) fn set_mcu_at(&mut self, ap_ticks: u64) {
        self.link.last = Some(ap_ticks);
    }

    /// How the scanner turns for the next interval.
    pub(crate) fn scanner_table(&mut self) -> Table {
        self.scene.table()
    }

    /// Note how far the two clocks are apart now.
    pub(crate) fn sample_sync(&mut self) {
        let now = self.ticks;
        self.link.sample_sync(now);
    }

    /// Bookkeeping common to every report of the MCU.
    pub(crate) fn note(&mut self, frame: &FromMcu, out: &mut Listener) -> Result<(), Error> {
        self.link.note(frame, self.ticks, out)
    }

    /// Show the MCU console and queue its bytes for the AP.
    pub(crate) fn receive(&mut self, frame: &FromMcu, out: &mut Listener) -> Result<(), Error> {
        self.link.receive(frame, self.ticks, out)
    }

    /// [`lead`](super::lead) of the link, once it has opened.
    pub(crate) fn mcu_lead(&self) -> Option<i64> {
        super::lead(self.link.epochs())
    }

    /// The link opens at AP tick `now`, after the MCU ran its own start and
    /// reported `boot`. What it sent meanwhile reaches nobody.
    pub(crate) fn link_opened(
        &mut self,
        now: u64,
        boot: &FromMcu,
        out: &mut Listener,
    ) -> Result<(), Error> {
        // Known before the boot's lines are relayed, so that they carry their
        // own moments; the link is open only once `last` is set.
        (self.link.ap_epoch, self.link.mcu_epoch) = (now, boot.ticks);
        self.link.relay(boot, self.ticks, out)?;
        self.trace(boot, out)?;
        if !boot.ready || boot.events.iter().any(|event| event[1] == 3) {
            return Err(Error::fault("the MCU was not ready when the link opened"));
        }
        self.link.startup = boot.events.iter().filter(|event| event[1] == 2).count() as u64;
        self.link.last = Some(now);
        Ok(())
    }

    /// Take in what the MCU sent and reported over a finished interval.
    pub(crate) fn trace(&mut self, frame: &FromMcu, out: &mut Listener) -> Result<(), Error> {
        self.tap.epochs = self.link.epochs();
        if let Some(events) = self.tap.take(frame) {
            self.tell(out, events)?;
        }
        self.trace_linux(false, out)
    }

    /// Send the Linux serial events that are due (all of them when `force`).
    pub(super) fn trace_linux(&mut self, force: bool, out: &mut Listener) -> Result<(), Error> {
        let clock = self
            .link
            .last
            .map(|_| (self.link.ap_epoch, self.link.mcu_epoch));
        for rows in self.linux_tap.batches(clock, self.ticks(), force) {
            self.tell(out, Report::LinuxEvents(rows))?;
        }
        Ok(())
    }

    /// The bytes and the state the report of an interval ends with.
    pub(crate) fn absorb(&mut self, state: &FromMcu, out: &mut Listener) -> Result<(), Error> {
        self.receive(state, out)?;
        self.trace(state, out)?;
        self.link.replies = state.replies;
        self.link.reports = state.received;
        if self.tap.on {
            if let Some(panel) = state.panel_pct {
                self.tell(
                    out,
                    Report::Panel {
                        pct: panel,
                        mcu_ticks: state.ticks,
                    },
                )?;
            }
        }
        if let Some(pct) = state.led_pwm_pct {
            // At most 10 Hz of LED telemetry.
            if state.ticks.saturating_sub(self.link.led_tick) >= 7_200_000 {
                self.link.led_tick = state.ticks;
                let at = self.link.moment(state.ticks);
                self.tell(
                    out,
                    Report::Lamp {
                        pct,
                        mcu_ticks: state.ticks,
                        at,
                    },
                )?;
            }
        }
        Ok(())
    }

    /// What the report says of the body and the world: the scanner, the
    /// compass, the sensors and the pose.
    pub(crate) fn observe(&mut self, frame: &FromMcu, out: &mut Listener) -> Result<(), Error> {
        let now = self.ticks();
        let drive = match self.chip.get(self.points.scanner_motor) {
            Value::Share(share) => Some(share),
            _ => None,
        };
        let receiving = self.chip.get(self.points.scanner) == Value::Level(true);
        for report in self.scene.spin(now, drive) {
            self.tell(out, report)?;
        }
        self.scene.ingest(&frame.rays, receiving);
        if let (Some([_, _, yaw]), Some([_, roll, pitch])) = (frame.pose, frame.z_roll_pitch) {
            self.compass.observe([roll, pitch, yaw]);
        }
        if let Some(slam) = self.slam.as_mut() {
            for ticks in self.scene.sent_ticks.drain(..) {
                slam.sample_ticks(ticks);
            }
            if let Some(pose) = frame.pose {
                slam.pose(frame.ticks, pose);
            }
        }
        if now >= self.scene.next_scan {
            self.scene.next_scan = (now / SCAN_PERIOD + 1) * SCAN_PERIOD;
            if !self.scene.scan.is_empty() {
                let rays = self.scene.take_scan();
                self.tell(out, Report::Scan(rays))?;
            }
        }
        if let Some(sense) = &frame.sense {
            let changed = crate::library_runner::names::changed(&mut self.sensed, sense);
            if !changed.is_empty() {
                let at = self.link.moment(frame.ticks);
                self.tell(
                    out,
                    Report::Sense {
                        mcu_ticks: frame.ticks,
                        values: changed,
                        at,
                    },
                )?;
            }
        }
        if now >= self.scene.next_pose {
            if let Some(pose) = frame.pose {
                let rays = std::mem::take(&mut self.scene.pose_rays);
                self.tell(out, Report::Pose { pose, rays })?;
            }
            while self.scene.next_pose <= now {
                self.scene.next_pose += POSE_PERIOD;
            }
        }
        Ok(())
    }
}
