// SPDX-License-Identifier: Apache-2.0
//! The board side of the microcontroller: requests, steps and what comes back.

use crate::{allwinner_r16::AP_CLOCK, tick};
use super::*;

impl Board {
    pub(super) fn request(&mut self, ticks: u64, rx: ApInputs, out: &mut dyn Write) -> Result<Frame, String> {
        let began = Instant::now();
        let frame = self.peer.step(ticks, rx, self.scene.table())?;
        self.waited += began.elapsed();
        self.mcu_host += Duration::from_nanos(frame.host_ns);
        self.link.note(&frame, out)?;
        Ok(frame)
    }

    pub(super) fn press(&mut self, key: char, out: &mut dyn Write) -> Result<Frame, String> {
        let frame = self.peer.button(key, KEY_MS)?;
        self.link.note(&frame, out)?;
        self.trace(&frame, out)?;
        Ok(frame)
    }

    /// Bring the MCU up to the AP's committed time. Returns the reply that
    /// carries new observations, if the MCU moved.
    pub(super) fn open_link(&mut self, now: u64, out: &mut dyn Write) -> Result<(), String> {
        // The MCU finishes its own reset before the AP opens the port.
        // What it sends meanwhile reaches nobody.
        let boot = self.request(MCU_BOOT, ApInputs::default(), out)?;
        self.link.relay(&boot, out)?;
        self.trace(&boot, out)?;
        if !boot.ready || boot.events.iter().any(|event| event[1] == 3) {
            return Err("the MCU was not ready when the link opened".into());
        }
        self.link.startup = boot.events.iter().filter(|event| event[1] == 2).count() as u64;
        self.link.last = Some(now);
        self.link.ap_epoch = now;
        self.link.mcu_epoch = boot.ticks;
        Ok(())
    }

    /// Take in what the MCU sent and reported over a finished interval.
    pub(super) fn trace(&mut self, frame: &Frame, out: &mut dyn Write) -> Result<(), String> {
        if let Some(line) = self.tap.take(frame) {
            say(out, line)?;
        }
        self.trace_linux(false, out)
    }

    /// Send the Linux serial events that are due (all of them when `force`).
    pub(super) fn trace_linux(&mut self, force: bool, out: &mut dyn Write) -> Result<(), String> {
        let clock = self.link.last.map(|_| (self.link.ap_epoch, self.link.mcu_epoch));
        for line in self.linux_tap.lines(clock, self.ticks(), force) {
            say(out, line)?;
        }
        Ok(())
    }

    pub(super) fn absorb(&mut self, state: &Frame, out: &mut dyn Write) -> Result<(), String> {
        self.link.receive(state, out)?;
        self.trace(state, out)?;
        self.link.replies = state.replies;
        self.link.reports = state.received;
        if self.tap.on {
            if let Some(panel) = state.panel_pct {
                let [a, b, c, d] = panel.map(|v| v.map_or_else(|| "-".into(), |n| format!("{n:.1}")));
                say(out, format!("PANEL_HIGH_PCT PB10={a} PB3={b} PC7={c} PB11={d} tick={}", state.ticks))?;
            }
        }
        if let Some(pct) = state.led_pwm_pct {
            // At most 10 Hz of LED telemetry.
            if state.ticks.saturating_sub(self.link.led_tick) >= 7_200_000 {
                self.link.led_tick = state.ticks;
                say(out, format!("LED_PWM tim2_ch3_pct={pct:.1} tick={}", state.ticks))?;
            }
        }
        Ok(())
    }

    /// Serial coupling.
    pub(super) fn step_mcu(&mut self, force: bool, out: &mut dyn Write) -> Result<Option<Frame>, String> {
        let now = self.ticks();
        if self.link.last.is_none() {
            self.open_link(now, out)?;
        }
        self.link.sample_sync(now);
        let last = self.link.last.unwrap_or(now);
        let delta = now - last;
        if self.ap_link.is_empty() && !force && delta < PEER_QUANTUM {
            return Ok(None);
        }
        let pending = self.ap_link.take(last);
        let sent = pending.uart as u64;
        let mut moved = None;
        if !pending.is_empty() {
            if delta > 0 {
                moved = Some(self.request(AP_CLOCK.tick(now) - AP_CLOCK.tick(last), pending, out)?);
            } else {
                let state = self.request(0, pending, out)?;
                if force {
                    self.link.receive(&state, out)?;
                    moved = Some(state);
                }
            }
            self.link.tx += sent;
        }
        if delta == 0 {
            return Ok(moved);
        }
        let state = match moved {
            Some(state) => state,
            None => self.request(AP_CLOCK.tick(now) - AP_CLOCK.tick(last), ApInputs::default(), out)?,
        };
        self.link.last = Some(now);
        self.link.sample_sync(now);
        self.absorb(&state, out)?;
        Ok(Some(state))
    }

    /// AP time the next slice commits: one quantum, or less to land exactly
    /// on the scheduled key press.
    pub(super) fn next_step(&self) -> u64 {
        let scheduled = self.auto_clean && self.clean.is_none();
        if scheduled && self.target.is_some() && CLEAN_AT > self.ticks() {
            QUANTUM.min(CLEAN_AT - self.ticks())
        } else {
            QUANTUM
        }
    }

    /// Parallel coupling. Wait for the interval the MCU ran beside the last
    /// AP slice.
    pub(super) fn collect(&mut self, out: &mut dyn Write) -> Result<(), String> {
        if !self.flying {
            return Ok(());
        }
        self.flying = false;
        let began = Instant::now();
        let frame = self.peer.finish()?;
        self.waited += began.elapsed();
        self.mcu_host += Duration::from_nanos(frame.host_ns);
        self.link.note(&frame, out)?;
        self.absorb(&frame, out)?;
        self.observe(&frame, out)
    }

    /// Parallel coupling. Collect the interval in flight, then decide whether
    /// the AP has to wait for the MCU to cover the time it is still behind.
    ///
    /// After a slice the MCU is behind only by the few microseconds the AP's
    /// own timer accesses added (48 ticks each); that remainder rides with
    /// the next interval. After an idle jump it is behind by the whole jump,
    /// and the AP may not continue without what the MCU sent meanwhile.
    /// `exact` is for a key press, which must land at the AP's time.
    pub(super) fn settle(&mut self, exact: bool, out: &mut dyn Write) -> Result<(), String> {
        let now = self.ticks();
        if self.link.last.is_none() {
            self.open_link(now, out)?;
        }
        let landed = self.flying;
        self.collect(out)?;
        self.link.sample_sync(now);
        let last = self.link.last.unwrap_or(now);
        if last > now {
            // A slice that ran beside the MCU left it one step ahead, and the
            // next one closes the gap. A key pressed after a run that ended on
            // such a slice finds it there: there is nothing to settle.
            if last - now <= QUANTUM {
                return Ok(());
            }
            return Err("the MCU was started past the AP clock".into());
        }
        let waiting = !self.ap_link.is_empty();
        // Even a zero-duration interval can carry multiple PA12 edges.
        if self.ap_link.has_edges()
            || (last < now && (exact || now - last >= PEER_QUANTUM || (waiting && !landed)))
        {
            let pending = self.ap_link.take(last);
            self.link.tx += pending.uart as u64;
            let frame = self.request(AP_CLOCK.tick(now) - AP_CLOCK.tick(last), pending, out)?;
            self.link.last = Some(now);
            self.link.sample_sync(now);
            self.caught_up += 1;
            self.absorb(&frame, out)?;
            self.observe(&frame, out)?;
        }
        Ok(())
    }

    /// Parallel coupling. Start the MCU on the interval the AP is about to
    /// execute, from wherever the MCU stands to the least the AP clock will
    /// read after the slice. It takes the bytes the AP wrote in earlier
    /// slices; the ones from this slice follow with the next interval, so
    /// neither side needs anything the other has not finished.
    pub(super) fn launch(&mut self) -> Result<(), String> {
        let Some(last) = self.link.last else {
            return Ok(());
        };
        let now = self.ticks();
        if self.flying || last > now {
            return Err("the MCU was not settled before the AP slice".into());
        }
        let end = now + self.next_step();
        let pending = self.ap_link.take(last);
        self.link.tx += pending.uart as u64;
        self.launched += 1;
        self.fed += u64::from(pending.uart != 0);
        self.peer.begin(AP_CLOCK.tick(end) - AP_CLOCK.tick(last), pending, self.scene.table())?;
        self.link.last = Some(end);
        self.flying = true;
        Ok(())
    }

    pub(super) fn observe(&mut self, frame: &Frame, out: &mut dyn Write) -> Result<(), String> {
        let now = self.ticks();
        let drive = match self.chip.get(self.points.scanner_motor) {
            Value::Share(share) => Some(share),
            _ => None,
        };
        let receiving = self.chip.get(self.points.scanner) == Value::Level(true);
        for line in self.scene.spin(now, drive) {
            say(out, line)?;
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
                say(out, rays)?;
            }
        }
        if let Some(sense) = &frame.sense {
            let mut line = format!("SENSE at_ns={}", tick::ns(frame.ticks));
            let head = line.len();
            for &(name, _, value) in sense {
                if self.sensed.insert(name, value) != Some(value) {
                    line.push_str(&format!(" {name}={value}"));
                }
            }
            if line.len() > head {
                say(out, line)?;
            }
        }
        if now >= self.scene.next_pose {
            if let Some([x, y, yaw]) = frame.pose {
                let rays = std::mem::take(&mut self.scene.pose_rays);
                say(out, format!("POSE x={x:.4} y={y:.4} yaw={yaw:.4} rays={rays}"))?;
            }
            while self.scene.next_pose <= now {
                self.scene.next_pose += POSE_PERIOD;
            }
        }
        Ok(())
    }

    /// The faults whose time has come, at this slice boundary.
    pub(super) fn apply_faults(&mut self, out: &mut dyn Write) -> Result<(), String> {
        while let Some(index) = self.faults.iter().position(|f| f.at <= self.ticks()) {
            let mut fault = self.faults.remove(index);
            // Before the link opens there is no interval to close, and
            // opening it here would shift the link.
            if self.link.last.is_some() {
                self.advance_peer(true, out)?;
            }
            let ending = fault.id.is_none();
            let d = crate::physics::disturbances::Disturbance::from_spec(&fault.spec, ending, &[])?;
            self.peer.disturb(d)?;
            let ns = tick::ns(AP_CLOCK.tick(self.ticks()));
            say(out, format!("{} at_ns={ns}", crate::physics::disturbances::record(&fault.spec, ending)))?;
            if let Some(id) = fault.id.take() {
                say(out, format!("CONTROL_FAULT id={id} at_ns={ns}"))?;
                if let Some(duration) = fault.spec.duration {
                    fault.at = self.ticks() + AP_CLOCK.cycles(tick::at_ns(duration.0)).max(1);
                    self.faults.push(fault);
                }
            }
        }
        Ok(())
    }

    pub(super) fn advance_peer(&mut self, force: bool, out: &mut dyn Write) -> Result<(), String> {
        if self.parallel {
            return self.settle(force, out);
        }
        if let Some(frame) = self.step_mcu(force, out)? {
            self.observe(&frame, out)?;
        }
        Ok(())
    }

    /// The scheduled Start/Clean press of an unattended run.
    pub(super) fn press_clean(&mut self, out: &mut dyn Write) -> Result<(), String> {
        // Commit the residual AP interval before changing the GPIO.
        self.advance_peer(true, out)?;
        let at = self.seconds_now();
        match self.press('A', out) {
            Ok(frame) => {
                let acked = frame.key_count > 0;
                self.link.receive(&frame, out)?;
                self.observe(&frame, out)?;
                let last = frame.last_key.map_or("None".into(), |key| format!("'{key}'"));
                // Field layout kept from the reference host; run checks hash it.
                say(out, format!(
                    "EXPLORE_BUTTON t_abs={at:.6} acked={} btn_field={{'anyPressed': {}, \
                     'keyCount': {}, 'lastKey': {last}}} btn_error=None",
                    python_bool(acked),
                    python_bool(frame.key_pressed),
                    frame.key_count,
                ))?;
                self.clean = Some(acked);
            }
            Err(error) => {
                say(out, format!(
                    "EXPLORE_BUTTON t_abs={at:.6} acked=False btn_field=None btn_error={error}"
                ))?;
                self.clean = Some(false);
                self.clean_error = Some(error);
            }
        }
        // The key reaching the GPIO does not establish movement; the run
        // check measures that separately.
        if self.clean != Some(true) {
            say(out, "START_UNRESOLVED")?;
        }
        Ok(())
    }
}
