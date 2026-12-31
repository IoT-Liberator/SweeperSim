// SPDX-License-Identifier: Apache-2.0
//! The S50's two halves as a run turns them: the Linux half one slice of its
//! processor at a time, the motion half one interval for each, which it reports
//! once. Only the thread that turns them takes a report and tells what it says,
//! so the order of what is told is a matter of virtual time and never of which
//! thread was faster.
//!
//! The order of the steps in one scheduling slice is the order the OEM image was
//! validated against: changing it changes what the guest sees.
//!
//! The AP and the MCU can be coupled in two ways. Serial: the AP executes a
//! slice, then waits while the MCU runs the same interval with the bytes the
//! AP just wrote. Only one of them ever works, and this is the timeline of
//! the reference run. Parallel: the MCU runs the interval on its own thread
//! while the AP executes the slice, and the two exchange bytes only at the
//! slice boundary, so AP bytes reach the MCU one slice (0.5 ms) later.

use super::{
    link::{ApInputs, FromMcu, Mcu},
    linux::{Config, LinuxHalf, Listener, Pressed, Publish, Report, KEY_MS, MCU_BOOT, QUANTUM},
};
use crate::{
    observe::telemetry::Recorder as Telemetry,
    processor::{allwinner_r16::AP_CLOCK, Inspect, Inspected},
    session::FaultSpec,
};
use std::time::{Duration, Instant};
use sweepersim_error::Error;

/// The MCU is stepped every 2 ms of AP time unless AP bytes are waiting.
const PEER_QUANTUM: u64 = 48_000;

/// Opens what stands in the MCU's place and hands it the run's telemetry.
pub(super) trait OpenMcu: FnOnce(Option<Telemetry>) -> Result<Box<dyn Mcu>, Error> {}
impl<F: FnOnce(Option<Telemetry>) -> Result<Box<dyn Mcu>, Error>> OpenMcu for F {}

pub(super) struct Halves {
    pub(super) linux: LinuxHalf,
    mcu: Box<dyn Mcu>,
    /// Run the MCU beside the AP instead of in turns with it.
    parallel: bool,
    /// The MCU is running an interval whose report has not been collected.
    flying: bool,
    /// That report, taken in early to read the MCU.
    held: Option<FromMcu>,
    /// Intervals started beside an AP slice, and how many carried AP bytes.
    launched: u64,
    fed: u64,
    /// Intervals the AP waited for after it had skipped idle time.
    caught_up: u64,
    /// Host time the AP thread spent waiting for the MCU, and the host time
    /// the MCU worked. Diagnostic only.
    waited: Duration,
    mcu_host: Duration,
    /// When the next progress report is due, in host time.
    next_progress: Instant,
    /// A wall-clock wait after an idle jump is settled only once the MCU has
    /// caught up with it.
    deferred: bool,
}

impl Halves {
    /// Both halves switched off at time zero, with what `publish` asks to see.
    pub(super) fn open(
        config: &Config,
        publish: Publish,
        recorder: Option<Telemetry>,
        open_mcu: impl OpenMcu,
    ) -> Result<Self, Error> {
        let (linux, recorder) = LinuxHalf::open(config, recorder)?;
        let mcu = open_mcu(recorder)?;
        let mut halves = Self::of(linux, mcu, config.parallel);
        if publish.board_view || publish.battery_soc.is_some() {
            halves
                .mcu
                .configure(publish.battery_soc, publish.board_view)?;
        }
        halves.linux.publish(config, publish)?;
        Ok(halves)
    }

    fn of(linux: LinuxHalf, mcu: Box<dyn Mcu>, parallel: bool) -> Self {
        let next_progress = linux.started();
        Self {
            linux,
            mcu,
            parallel,
            flying: false,
            held: None,
            launched: 0,
            fed: 0,
            caught_up: 0,
            waited: Duration::ZERO,
            mcu_host: Duration::ZERO,
            next_progress,
            deferred: false,
        }
    }

    /// One slice, with what is due before it; `false` when the run is over.
    pub(super) fn turn(&mut self, out: &mut Listener) -> Result<bool, Error> {
        if !self.linux.begin_turn(&mut self.next_progress, out)? {
            return Ok(false);
        }

        // One slice of AP time, landing exactly on the scheduled key press,
        // which is made before the AP runs the slice that ends there.
        let press = self.linux.press_due();
        let step = self.next_step();
        self.linux.commit_ticks(step);
        if press.is_some_and(|at| self.linux.ticks() >= at) && self.linux.mcu_at().is_some() {
            self.press_clean(out)?;
        }

        // The MCU runs once the link is in use.
        if self.linux.mcu_in_use() {
            self.advance(false, out)?;
            if self.deferred {
                self.linux.commit_clock(false);
                self.deferred = false;
            }
            self.linux.receive_from_mcu(step)?;
        }
        self.linux.receive_from_scanner(step)?;

        if let Some(skipped) = self.quantum(out)? {
            if self.linux.paces_past(skipped) {
                self.deferred = true;
            }
            self.linux.commit_clock(self.deferred);
            return Ok(true);
        }
        self.linux.commit_clock(false);
        self.linux.console(out)?;
        Ok(true)
    }

    /// Run the AP over one slice and take in what it sent. In parallel mode the
    /// MCU starts on the interval as soon as the AP says it may. `Some`: the AP
    /// slept, and skipped that many ticks.
    fn quantum(&mut self, out: &mut Listener) -> Result<Option<u64>, Error> {
        if self.linux.begin_slice()? && self.parallel {
            // From here to the next slice boundary both processors run.
            self.launch()?;
        }
        let Self { linux, mcu, .. } = self;
        linux.finish_slice(
            &mut |at, bus, address, record| mcu.compass(at, bus, address, record),
            out,
        )
    }

    /// AP time the next slice commits: one quantum, or less to land exactly
    /// on the scheduled key press.
    fn next_step(&self) -> u64 {
        let now = self.linux.ticks();
        match self.linux.press_due() {
            Some(at) if self.linux.has_end() && at > now => QUANTUM.min(at - now),
            _ => QUANTUM,
        }
    }

    /// Run the MCU for `ticks` of the AP's clock ahead of `from`, and wait.
    fn request(&mut self, ticks: u64, rx: ApInputs, out: &mut Listener) -> Result<FromMcu, Error> {
        let table = self.linux.scanner_table();
        let began = Instant::now();
        let frame = self.mcu.step(ticks, rx, table)?;
        self.waited += began.elapsed();
        self.mcu_host += Duration::from_nanos(frame.host_ns);
        self.linux.note(&frame, out)?;
        Ok(frame)
    }

    fn open_link(&mut self, out: &mut Listener) -> Result<(), Error> {
        // The MCU finishes its own reset before the AP opens the port.
        let now = self.linux.ticks();
        let boot = self.request(MCU_BOOT, ApInputs::default(), out)?;
        self.linux.link_opened(now, &boot, out)
    }

    /// Bring the MCU up to the AP's committed time, or as close as the coupling
    /// asks; `force`: to it.
    fn advance(&mut self, force: bool, out: &mut Listener) -> Result<(), Error> {
        if self.parallel {
            return self.settle(force, out);
        }
        if let Some(frame) = self.step_in_turn(force, out)? {
            self.linux.observe(&frame, out)?;
        }
        Ok(())
    }

    /// Serial coupling. Returns the report that carries new observations, if
    /// the MCU moved.
    fn step_in_turn(&mut self, force: bool, out: &mut Listener) -> Result<Option<FromMcu>, Error> {
        if self.linux.mcu_at().is_none() {
            self.open_link(out)?;
        }
        let now = self.linux.ticks();
        self.linux.sample_sync();
        let last = self.linux.mcu_at().unwrap_or(now);
        let delta = now - last;
        if !self.linux.written() && !force && delta < PEER_QUANTUM {
            return Ok(None);
        }
        let ticks = AP_CLOCK.tick(now) - AP_CLOCK.tick(last);
        let pending = self.linux.take_written(last);
        let sent = pending.uart as u64;
        let mut moved = None;
        if !pending.is_empty() {
            if delta > 0 {
                moved = Some(self.request(ticks, pending, out)?);
            } else {
                let state = self.request(0, pending, out)?;
                if force {
                    self.linux.receive(&state, out)?;
                    moved = Some(state);
                }
            }
            self.linux.count_sent(sent);
        }
        if delta == 0 {
            return Ok(moved);
        }
        let state = match moved {
            Some(state) => state,
            None => self.request(ticks, ApInputs::default(), out)?,
        };
        self.linux.set_mcu_at(now);
        self.linux.sample_sync();
        self.linux.absorb(&state, out)?;
        Ok(Some(state))
    }

    /// Parallel coupling. Wait for the interval the MCU ran beside the last
    /// AP slice.
    fn collect(&mut self, out: &mut Listener) -> Result<(), Error> {
        if !self.flying {
            return Ok(());
        }
        self.flying = false;
        let began = Instant::now();
        let frame = match self.held.take() {
            Some(frame) => frame,
            None => self.mcu.finish()?,
        };
        self.waited += began.elapsed();
        self.mcu_host += Duration::from_nanos(frame.host_ns);
        self.linux.note(&frame, out)?;
        self.linux.absorb(&frame, out)?;
        self.linux.observe(&frame, out)
    }

    /// Parallel coupling. Collect the interval in flight, then decide whether
    /// the AP has to wait for the MCU to cover the time it is still behind.
    ///
    /// After a slice the MCU is behind only by the few microseconds the AP's
    /// own timer accesses added (48 ticks each); that remainder rides with
    /// the next interval. After an idle jump it is behind by the whole jump,
    /// and the AP may not continue without what the MCU sent meanwhile.
    /// `exact` is for a key press, which must land at the AP's time.
    fn settle(&mut self, exact: bool, out: &mut Listener) -> Result<(), Error> {
        if self.linux.mcu_at().is_none() {
            self.open_link(out)?;
        }
        let now = self.linux.ticks();
        let landed = self.flying;
        self.collect(out)?;
        self.linux.sample_sync();
        let last = self.linux.mcu_at().unwrap_or(now);
        if last > now {
            // A slice that ran beside the MCU left it one step ahead, and the
            // next one closes the gap. A key pressed after a run that ended on
            // such a slice finds it there: there is nothing to settle.
            if last - now <= QUANTUM {
                return Ok(());
            }
            return Err(Error::fault("the MCU was started past the AP clock"));
        }
        let waiting = self.linux.written();
        // Even a zero-duration interval can carry multiple PA12 edges.
        if self.linux.written_edges()
            || (last < now && (exact || now - last >= PEER_QUANTUM || (waiting && !landed)))
        {
            let pending = self.linux.take_written(last);
            self.linux.count_sent(pending.uart as u64);
            let frame = self.request(AP_CLOCK.tick(now) - AP_CLOCK.tick(last), pending, out)?;
            self.linux.set_mcu_at(now);
            self.linux.sample_sync();
            self.caught_up += 1;
            self.linux.absorb(&frame, out)?;
            self.linux.observe(&frame, out)?;
        }
        Ok(())
    }

    /// Parallel coupling. Start the MCU on the interval the AP is about to
    /// execute, from wherever the MCU stands to the least the AP clock will
    /// read after the slice. It takes the bytes the AP wrote in earlier
    /// slices; the ones from this slice follow with the next interval, so
    /// neither side needs anything the other has not finished.
    fn launch(&mut self) -> Result<(), Error> {
        let Some(last) = self.linux.mcu_at() else {
            return Ok(());
        };
        let now = self.linux.ticks();
        if self.flying || last > now {
            return Err(Error::fault("the MCU was not settled before the AP slice"));
        }
        let end = now + self.next_step();
        let pending = self.linux.take_written(last);
        self.linux.count_sent(pending.uart as u64);
        self.launched += 1;
        self.fed += u64::from(pending.uart != 0);
        let table = self.linux.scanner_table();
        self.mcu
            .begin(AP_CLOCK.tick(end) - AP_CLOCK.tick(last), pending, table)?;
        self.linux.set_mcu_at(end);
        self.flying = true;
        Ok(())
    }

    /// Press panel key `A`, `B` or `C` now; the report is taken in as any.
    fn press(&mut self, key: char, out: &mut Listener) -> Result<FromMcu, Error> {
        let frame = self.mcu.button(key, KEY_MS)?;
        self.linux.note(&frame, out)?;
        self.linux.trace(&frame, out)?;
        Ok(frame)
    }

    /// Press panel key `A`, `B` or `C`, and say whether the robot took it.
    pub(super) fn key(&mut self, key: char, out: &mut Listener) -> Result<(), Error> {
        self.advance(true, out)?;
        let frame = self.press(key, out)?;
        self.linux.receive(&frame, out)?;
        self.linux.observe(&frame, out)?;
        let name = ["KeyA", "KeyB", "KeyC"][usize::from(key as u8 - b'A')];
        let acknowledged = frame.key_pressed && frame.last_key == Some(name);
        self.linux.tell(out, Report::Key { key, acknowledged })
    }

    /// The scheduled Start/Clean press of an unattended run.
    fn press_clean(&mut self, out: &mut Listener) -> Result<(), Error> {
        // Commit the residual AP interval before changing the GPIO.
        self.advance(true, out)?;
        let at = self.linux.seconds_now();
        match self.press('A', out) {
            Ok(frame) => {
                let acked = frame.key_count > 0;
                self.linux.receive(&frame, out)?;
                self.linux.observe(&frame, out)?;
                let keys = Pressed {
                    acknowledged: acked,
                    any_pressed: frame.key_pressed,
                    count: frame.key_count,
                    last: frame.last_key,
                };
                self.linux.tell(
                    out,
                    Report::CleanPressed {
                        at,
                        outcome: Ok(keys),
                    },
                )?;
                self.linux.clean = Some(acked);
            }
            Err(error) => {
                self.linux.tell(
                    out,
                    Report::CleanPressed {
                        at,
                        outcome: Err(error.to_string()),
                    },
                )?;
                self.linux.clean = Some(false);
                self.linux.clean_error = Some(error.to_string());
            }
        }
        // The key reaching the GPIO does not establish movement; the run
        // check measures that separately.
        if self.linux.clean != Some(true) {
            self.linux.tell(out, Report::StartUnresolved)?;
        }
        Ok(())
    }

    /// Change the world or a part as `spec` says; `ending`: undo what had a
    /// duration.
    pub(super) fn disturb(
        &mut self,
        spec: &FaultSpec,
        ending: bool,
        out: &mut Listener,
    ) -> Result<(), Error> {
        let change = self.linux.disturbance(spec, ending)?;
        // Before the link opens there is no interval to close, and opening it
        // here would shift the link.
        if self.linux.mcu_at().is_some() {
            self.advance(true, out)?;
        }
        self.mcu.disturb(change)?;
        self.linux.disturbed(spec, ending, out)
    }

    /// Read the MCU without changing it, or how the run is sliced: a report of
    /// an interval that runs beside the AP is kept for the next slice.
    pub(super) fn inspect(&mut self, what: Inspect) -> Result<Inspected, Error> {
        if self.flying && self.held.is_none() {
            self.held = Some(self.mcu.finish()?);
        }
        self.mcu
            .inspect(what)?
            .inspected
            .unwrap_or_else(|| Err(Error::fault("no answer")))
    }

    /// After the last slice: the MCU's last interval, the totals and, after an
    /// automatic press, how the run came out.
    pub(super) fn land(&mut self, out: &mut Listener) -> Result<(), Error> {
        let landed = self.collect(out);
        self.linux.land(landed, out)
    }

    /// Account for the link even when the run failed.
    pub(super) fn summary(&mut self, out: &mut Listener) -> Result<(), Error> {
        self.linux.summary(out)?;
        if !self.parallel {
            return Ok(());
        }
        // Host times vary from run to run; everything else here is a function
        // of virtual time.
        let coupling = Report::Coupling {
            slices: self.launched,
            with_ap_bytes: self.fed,
            caught_up: self.caught_up,
            ap_waited_s: self.waited.as_secs_f64(),
            mcu_host_s: self.mcu_host.as_secs_f64(),
        };
        self.linux.tell(out, coupling)
    }
}

#[cfg(test)]
mod tests;
