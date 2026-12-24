// SPDX-License-Identifier: Apache-2.0
//! The control commands of a run.

use super::*;

impl Board {
    pub(super) fn command(&mut self, command: Command, out: &mut Listener) -> Result<(), String> {
        match command {
            Command::Quit => self.quit = true,
            Command::Trace(on) => {
                self.tap.on = on;
                if !self.tap.on {
                    if let Some(events) = self.tap.flush(0) {
                        self.tell(out, events)?;
                    }
                    self.trace_linux(true, out)?;
                }
                self.linux_tap.on = self.tap.on;
                self.chip.trace(self.tap.on);
                self.tell(out, Report::Tracing(self.tap.on))?;
            }
            Command::Pause => {
                self.pause_at = None;
                // A paused observer sees everything up to the pause.
                if let Some(events) = self.tap.flush(0) {
                    self.tell(out, events)?;
                }
                self.trace_linux(true, out)?;
                if self.paused.is_none() {
                    self.paused = Some(Instant::now());
                    self.tell(out, Report::Paused(true))?;
                }
            }
            Command::Resume => {
                if let Some(since) = self.paused.take() {
                    // Paused wall time belongs to neither the speed estimate
                    // nor the pacing reference.
                    self.start += since.elapsed();
                    self.pace_wall = Instant::now();
                    self.pace_ticks = self.ticks();
                    self.tell(out, Report::Paused(false))?;
                }
            }
            Command::Key(key) => {
                self.advance_peer(true, out)?;
                let frame = self.press(key, out)?;
                self.link.receive(&frame, self.ticks, out)?;
                self.observe(&frame, out)?;
                let name = ["KeyA", "KeyB", "KeyC"][usize::from(key as u8 - b'A')];
                let acknowledged = frame.key_pressed && frame.last_key == Some(name);
                self.tell(out, Report::Key { key, acknowledged })?;
            }
            Command::RobotMap(period) => {
                let now = self.ticks();
                self.robot_map = period.map(|seconds| RobotMap::new(seconds, now));
                self.tell(out, Report::RobotMapEvery(period))?;
            }
            Command::Fault { id, at_ns, spec } => match Fault::scheduled(id, at_ns, spec, &self.floors) {
                Some(fault) => self.faults.push(fault),
                None => self.refuse(out, None, apps_text::FAULT_USAGE)?,
            },
            Command::PauseAt { ns } => {
                self.pause_at = Some((u128::from(ns) * u128::from(AP_HZ)).div_ceil(1_000_000_000) as u64);
            }
            Command::Inspect(query) => {
                // Only take the reply of an interval already running: a read
                // must not change how the run is sliced.
                if self.parallel {
                    self.collect(out)?;
                }
                let answer = self.peer.inspect(query)?.inspected.unwrap_or_else(|| Err("no answer".into()));
                self.tell(out, Report::Inspected(answer))?;
            }
            Command::Uart0 { ticket, bytes } => {
                if self.chip.waiting(self.points.console) + bytes.len() > 65_536 {
                    return self.refuse(out, Some(ticket), "UART0 input queue full");
                }
                let count = bytes.len();
                for byte in bytes {
                    self.chip.send(self.points.console, byte)?;
                    self.console_pending = true;
                    self.linux_tap.uart0(true, self.ticks, byte);
                }
                self.tell(out, Report::Uart0Queued { ticket, count })?;
            }
        }
        Ok(())
    }

    fn refuse(&self, out: &mut Listener, ticket: Option<u64>, why: &str) -> Result<(), String> {
        self.tell(out, Report::Refused { ticket, why: why.into() })
    }

    pub(super) fn poll_control(
        &mut self,
        out: &mut Listener,
        control: &mut Control,
    ) -> Result<(), String> {
        loop {
            while let Some(said) = control() {
                match said {
                    Ok(command) => self.command(command, out)?,
                    Err(why) => self.refuse(out, None, &why)?,
                }
                if self.quit {
                    return Ok(());
                }
            }
            if self.paused.is_none() {
                return Ok(());
            }
            thread::sleep(Duration::from_millis(10));
        }
    }
}
