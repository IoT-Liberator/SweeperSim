// SPDX-License-Identifier: Apache-2.0
//! One scheduling slice of the application processor, and the loop over them.

use super::*;
use crate::processor::Reading;

/// What a run keeps from one slice to the next, beside the board itself.
pub(super) struct Turns {
    /// When the next progress report is due, in host time.
    next_progress: Instant,
    /// A wall-clock wait after an idle jump is settled only once the MCU has
    /// caught up with it.
    deferred: bool,
}

impl Board {
    /// Only emulation advances virtual time. Work for the MCU already costs
    /// host time, so a slow interval is turned into at most one pacing batch
    /// of credit.
    pub(super) fn commit_clock(&mut self, defer_sleep: bool) {
        let ticks = self.ticks();
        let gap = self.link.sample_sync(ticks);
        if !self.realtime || defer_sleep {
            return;
        }
        let delta = ticks - self.pace_ticks;
        if delta < PACE_QUANTUM {
            return;
        }
        let due = self.pace_wall + Duration::from_secs_f64(delta as f64 / HZ as f64);
        let mut now = Instant::now();
        if due > now {
            self.sleep_gap_peak_us = self.sleep_gap_peak_us.max(gap.abs());
            thread::sleep(due - now);
            now = Instant::now();
        }
        self.pace_ticks = ticks;
        // Count from the deadline, not from when the sleep returned: a sleep
        // comes back a millisecond or so late, and counting from `now` lost
        // that every 20 ms, a tenth of the speed. For the same reason a batch
        // that ran slightly slow may be made up by the next one, but never
        // more than one batch of it: a slow stretch is not fast-forwarded.
        let batch = Duration::from_secs_f64(PACE_QUANTUM as f64 / HZ as f64);
        self.pace_wall = due.max(now.checked_sub(batch).unwrap_or(now));
    }

    /// Run the AP over one slice of `step` of its ticks and take in what it
    /// sent. In parallel mode the MCU starts on the interval as soon as the AP
    /// says it may. `Some`: the AP slept, and skipped that many ticks.
    pub(super) fn quantum(&mut self, out: &mut Listener) -> Result<Option<u64>, String> {
        for (point, field) in self.points.compasses.iter().zip(self.compass.fields) {
            self.chip.set(*point, Value::Numbers(field.to_vec()));
        }
        let until = AP_CLOCK.tick(self.ticks);
        if self.chip.begin(until)? >= until && self.parallel {
            // From here to the next slice boundary both processors run.
            self.launch()?;
        }
        let mut happened = std::mem::take(&mut self.happened);
        let finished = self.chip.finish(&mut happened);
        // A parallel launch already committed the peer to the next boundary.
        // Match that actual lead (possibly a shortened slice) on both wires.
        let phase = self.link.last.unwrap_or(0).saturating_sub(self.ticks);
        self.ticks = self.chip.counters().ticks;
        for event in happened.drain(..) {
            match event {
                Happened::Byte { at, port, byte } if port == self.points.console => {
                    self.console_out.push_back(byte);
                    self.linux_tap.uart0(false, AP_CLOCK.cycles(at), byte);
                }
                Happened::Byte { at, port, byte } if port == self.points.mcu => {
                    self.ap_link.byte(AP_CLOCK.cycles(at) + phase, byte);
                }
                Happened::Pin { at, pin, value } if pin == self.points.mcu_idle => {
                    if value.high() != self.mcu_idle {
                        self.mcu_idle = value.high();
                        self.ap_link.idle(AP_CLOCK.cycles(at) + phase, self.mcu_idle);
                    }
                }
                Happened::Pin { at, pin, value: Value::Numbers(volts) } => {
                    let volts = volts.first().copied().unwrap_or(0.0);
                    let supply = self.points.supply(pin);
                    self.linux_tap.peripheral(AP_CLOCK.cycles(at), 14, supply, (volts * 1000.0).round() as u64);
                }
                Happened::BusState { at, status, byte, .. } => {
                    self.linux_tap.peripheral(AP_CLOCK.cycles(at), 13, status.into(), byte.into());
                }
                Happened::Transfer { since_reset, bus, sent, received } => {
                    self.peer.compass(AP_CLOCK.cycles(since_reset), bus, sent[0], received)?;
                }
                Happened::Notice { line, ends } => {
                    self.tell(out, Report::Notice(line))?;
                    self.stop = ends.or(self.stop.take());
                }
                _ => {}
            }
        }
        self.happened = happened;
        let drained = self.console_pending && self.chip.waiting(self.points.console) == 0;
        self.console_pending &= !drained;
        self.drain_uart0(drained, out)?;
        finished?;
        Ok(self.chip.slept())
    }

    /// Make ready for the first slice, with what was asked before it.
    pub(super) fn begin(&mut self, out: &mut Listener, control: &mut Control) -> Result<Turns, String> {
        let turns = Turns { next_progress: Instant::now(), deferred: false };
        self.start = turns.next_progress;
        self.pace_wall = turns.next_progress;
        self.pace_ticks = self.ticks();
        // What the observer asked for before the start holds from the first tick.
        self.poll_control(out, control)?;
        Ok(turns)
    }

    /// One slice of the board, with what is due before it and the commands
    /// that came in; `false` when the run is over.
    pub(super) fn turn(&mut self, turns: &mut Turns, out: &mut Listener, control: &mut Control) -> Result<bool, String> {
        if self.quit || self.stop.is_some() {
            return Ok(false);
        }
        let manual = !self.auto_clean;
        let wall = Instant::now();
        if wall >= turns.next_progress {
            self.progress(out)?;
            turns.next_progress = wall + Duration::from_millis(350);
        }
        self.dump_maps(out)?;
        if self.klog.as_ref().is_some_and(|klog| self.ticks() >= klog.at) {
            let klog = self.klog.take().expect("checked");
            for line in klog.lines(&self.chip.read(RAM.into(), RAM_SIZE)?) {
                self.tell(out, Report::KernelMessage(line))?;
            }
        }
        self.publish_robot_map(out)?;
        if let Some(target) = self.target {
            if (manual || self.services) && self.ticks() >= target {
                return Ok(false);
            }
        }

        self.apply_faults(out)?;
        if self.pause_at.is_some_and(|at| self.ticks() >= at) {
            self.pause_at = None;
            self.tell(out, Report::Deadline { ap_ticks: self.ticks() })?;
            self.command(Command::Pause, out)?;
            self.poll_control(out, control)?;
            return Ok(true);
        }

        // One slice of AP time, landing exactly on the scheduled key press.
        let scheduled = self.auto_clean && self.clean.is_none();
        let step = self.next_step();
        self.ticks += step;
        if scheduled && self.link.last.is_some() && self.ticks() >= CLEAN_AT {
            self.press_clean(out)?;
        }

        // The MCU runs once the link is in use.
        if manual
            || self.link.last.is_some()
            || self.tail_has(b"MCU_READY")
            || self.ap_link.uart != 0
        {
            self.advance_peer(false, out)?;
            if turns.deferred {
                self.commit_clock(false);
                turns.deferred = false;
            }
            if self.chip.get(self.points.mcu) == Value::Level(true) {
                while self.chip.waiting(self.points.mcu) < 32 {
                    let Some(byte) = self.link.next_byte() else { break };
                    self.chip.send(self.points.mcu, byte)?;
                    if let Some(slam) = self.slam.as_mut() {
                        slam.mcu_byte(self.ticks - step, byte);
                    }
                }
            }
        }

        self.poll_control(out, control)?;
        if self.quit {
            return Ok(false);
        }

        // Frames exist only while the turntable turns, so the port needs
        // no gate of its own beyond the guest's receive interrupt.
        if self.chip.get(self.points.scanner) == Value::Level(true) {
            while self.chip.waiting(self.points.scanner) < 16 {
                let Some(byte) = self.scene.frames.pop_front() else { break };
                self.chip.send(self.points.scanner, byte)?;
                self.linux_tap.scanner(self.ticks - step, step, byte);
                if let Some(slam) = self.slam.as_mut() {
                    slam.lds_byte(self.ticks - step, byte, Epochs { ap: self.link.ap_epoch, mcu: self.link.mcu_epoch });
                }
            }
        }

        if let Some(skipped) = self.quantum(out)? {
            if self.realtime && self.link.last.is_some() && skipped > 0 {
                turns.deferred = true;
            }
            self.commit_clock(turns.deferred);
            return Ok(true);
        }
        self.commit_clock(false);
        self.console(out)?;
        Ok(true)
    }

    /// After the last slice: the MCU's last interval, the totals and, after an
    /// automatic press, how the run came out.
    pub(super) fn land(&mut self, out: &mut Listener) -> Result<(), String> {
        let manual = !self.auto_clean;
        let landed = self.collect(out);
        if let Some(stop) = self.stop.take() {
            return Err(format!("{stop} PC={:08x}", self.chip.counters().pc));
        }
        landed?;
        if manual || self.quit {
            self.totals(out)?;
            return self.progress(out);
        }
        self.progress(out)?;
        let totals = Report::ScannerTotals { sent: self.scene.sent, skipped: self.scene.skipped, rays: self.scene.pose_rays };
        self.tell(out, totals)?;
        self.totals(out)?;
        self.progress(out)?;
        if self.seconds.is_some_and(|s| s >= 120.0) && self.clean.is_none() {
            return Err("the Start/Clean press at 120 s was never sent".into());
        }
        if self.clean != Some(true) {
            let error = self.clean_error.clone();
            return self.tell(out, Report::ExploreUnresolved(error));
        }
        let missing = (0..MILESTONES.len()).find(|i| self.milestones & (1 << i) == 0);
        if let Some(missing) = missing.filter(|_| self.scripted) {
            return Err(format!("Missing milestone {}", MILESTONES[missing]));
        }
        self.tell(out, Report::ExploreOk)
    }
}
