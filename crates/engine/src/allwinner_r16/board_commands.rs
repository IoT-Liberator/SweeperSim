// SPDX-License-Identifier: Apache-2.0
//! The control commands of a run.

use super::*;

impl Board {
    pub(super) fn command(&mut self, line: &str, out: &mut Listener) -> Result<(), String> {
        let words: Vec<&str> = line.split_ascii_whitespace().collect();
        match words.as_slice() {
            [] => {}
            ["quit"] => self.quit = true,
            ["trace", state @ ("on" | "off")] => {
                self.tap.on = *state == "on";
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
            ["pause"] => {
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
            ["resume"] => {
                if let Some(since) = self.paused.take() {
                    // Paused wall time belongs to neither the speed estimate
                    // nor the pacing reference.
                    self.start += since.elapsed();
                    self.pace_wall = Instant::now();
                    self.pace_ticks = self.ticks();
                    self.tell(out, Report::Paused(false))?;
                }
            }
            ["key", key @ ("A" | "B" | "C")] => {
                self.advance_peer(true, out)?;
                let frame = self.press(key.as_bytes()[0] as char, out)?;
                self.link.receive(&frame, self.ticks, out)?;
                self.observe(&frame, out)?;
                let acknowledged = frame.key_pressed && frame.last_key == Some(["KeyA", "KeyB", "KeyC"][
                    usize::from(key.as_bytes()[0] - b'A')
                ]);
                let key = char::from(key.as_bytes()[0]);
                self.tell(out, Report::Key { key, acknowledged })?;
            }
            ["robot-map", value] => match robot_map_period(value) {
                Ok(period) => {
                    let now = self.ticks();
                    self.robot_map = period.map(|seconds| RobotMap::new(seconds, now));
                    self.tell(out, Report::RobotMapEvery(period))?;
                }
                Err(error) => self.tell(out, Report::Refused(format!("expected {error}")))?,
            },
            ["fault", words @ ..] => match Fault::parse(words, &self.floors) {
                Some(fault) => self.faults.push(fault),
                None => self.refuse(out, "expected fault ID AT_NS|- DUR_NS|- KIND TARGET on|off [NAME=N]")?,
            },
            ["pause-at", ns] => match ns.parse::<u64>() {
                Ok(ns) => self.pause_at = Some((u128::from(ns) * u128::from(AP_HZ)).div_ceil(1_000_000_000) as u64),
                Err(_) => self.refuse(out, "expected pause-at NS")?,
            },
            ["inspect", query @ ..] => {
                // Only take the reply of an interval already running: a read
                // must not change how the run is sliced.
                if self.parallel {
                    self.collect(out)?;
                }
                let answer = self.peer.inspect(query.join(" "))?.inspected.unwrap_or_else(|| Err("no answer".into()));
                self.tell(out, Report::Inspected(answer))?;
            }
            ["uart0", data @ ..] => {
                let Some(bytes) = hex_bytes(data) else {
                    return self.refuse(out, "expected uart0 HEXBYTES");
                };
                if self.chip.waiting(self.points.console) + bytes.len() > 65_536 {
                    return self.refuse(out, "UART0 input queue full");
                }
                let count = bytes.len();
                for byte in bytes {
                    self.chip.send(self.points.console, byte)?;
                    self.console_pending = true;
                    self.linux_tap.uart0(true, self.ticks, byte);
                }
                self.tell(out, Report::Uart0Queued(count))?;
            }
            _ => self.refuse(
                out,
                "expected key A/B/C, uart0 HEXBYTES, trace on/off, robot-map SECONDS|off, \
                 fault ID AT_NS|- DUR_NS|- KIND TARGET on|off [NAME=N], pause, pause-at NS, inspect QUERY, resume or quit",
            )?,
        }
        Ok(())
    }

    fn refuse(&self, out: &mut Listener, why: &str) -> Result<(), String> {
        self.tell(out, Report::Refused(why.into()))
    }

    pub(super) fn poll_control(
        &mut self,
        out: &mut Listener,
        control: &mut dyn FnMut() -> Option<String>,
    ) -> Result<(), String> {
        loop {
            while let Some(line) = control() {
                self.command(&line, out)?;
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
