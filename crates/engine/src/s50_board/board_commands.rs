// SPDX-License-Identifier: Apache-2.0
//! The control commands of a run.

use super::*;

impl Board {
    pub(super) fn command(&mut self, line: &str, out: &mut dyn Write) -> Result<(), String> {
        let words: Vec<&str> = line.split_ascii_whitespace().collect();
        match words.as_slice() {
            [] => {}
            ["quit"] => self.quit = true,
            ["trace", state @ ("on" | "off")] => {
                self.tap.on = *state == "on";
                if !self.tap.on {
                    if let Some(line) = self.tap.flush(0) {
                        say(out, line)?;
                    }
                    self.trace_linux(true, out)?;
                }
                self.linux_tap.on = self.tap.on;
                self.chip.trace(self.tap.on);
                say(out, format!("CONTROL_TRACE {state}"))?;
            }
            ["pause"] => {
                self.pause_at = None;
                // A paused observer sees everything up to the pause.
                if let Some(line) = self.tap.flush(0) {
                    say(out, line)?;
                }
                self.trace_linux(true, out)?;
                if self.paused.is_none() {
                    self.paused = Some(Instant::now());
                    say(out, "CONTROL_PAUSE on")?;
                }
            }
            ["resume"] => {
                if let Some(since) = self.paused.take() {
                    // Paused wall time belongs to neither the speed estimate
                    // nor the pacing reference.
                    self.start += since.elapsed();
                    self.pace_wall = Instant::now();
                    self.pace_ticks = self.ticks();
                    say(out, "CONTROL_PAUSE off")?;
                }
            }
            ["key", key @ ("A" | "B" | "C")] => {
                self.advance_peer(true, out)?;
                let frame = self.press(key.as_bytes()[0] as char, out)?;
                self.link.receive(&frame, out)?;
                self.observe(&frame, out)?;
                let ack = frame.key_pressed && frame.last_key == Some(["KeyA", "KeyB", "KeyC"][
                    usize::from(key.as_bytes()[0] - b'A')
                ]);
                say(out, format!("CONTROL_KEY key={key} ack={ack}"))?;
            }
            ["robot-map", value] => match robot_map_period(value) {
                Ok(period) => {
                    let now = self.ticks();
                    self.robot_map = period.map(|seconds| RobotMap::new(seconds, now));
                    match period {
                        Some(seconds) => say(out, format!("CONTROL_ROBOT_MAP every={seconds:.3}"))?,
                        None => say(out, "CONTROL_ROBOT_MAP off")?,
                    }
                }
                Err(error) => say(out, format!("CONTROL_ERROR expected {error}"))?,
            },
            ["fault", words @ ..] => match Fault::parse(words) {
                Some(fault) => self.faults.push(fault),
                None => say(out, "CONTROL_ERROR expected fault ID AT_NS|- DUR_NS|- KIND TARGET on|off [NAME=N]")?,
            },
            ["pause-at", ns] => match ns.parse::<u64>() {
                Ok(ns) => self.pause_at = Some((u128::from(ns) * u128::from(AP_HZ)).div_ceil(1_000_000_000) as u64),
                Err(_) => say(out, "CONTROL_ERROR expected pause-at NS")?,
            },
            ["inspect", query @ ..] => {
                // Only take the reply of an interval already running: a read
                // must not change how the run is sliced.
                if self.parallel {
                    self.collect(out)?;
                }
                match self.peer.inspect(query.join(" "))?.inspected {
                    Some(Ok(answer)) => say(out, format!("CONTROL_INSPECT ok {answer}"))?,
                    Some(Err(why)) => say(out, format!("CONTROL_INSPECT error {why}"))?,
                    None => say(out, "CONTROL_INSPECT error no answer")?,
                }
            }
            ["uart0", data @ ..] => {
                let Some(bytes) = hex_bytes(data) else {
                    return say(out, "CONTROL_ERROR expected uart0 HEXBYTES");
                };
                if self.chip.waiting(self.points.console) + bytes.len() > 65_536 {
                    return say(out, "CONTROL_ERROR UART0 input queue full");
                }
                let count = bytes.len();
                for byte in bytes {
                    self.chip.send(self.points.console, byte)?;
                    self.console_pending = true;
                    self.linux_tap.uart0(true, self.ticks, byte);
                }
                say(out, format!("CONTROL_UART0 queued={count}"))?;
            }
            _ => say(
                out,
                "CONTROL_ERROR expected key A/B/C, uart0 HEXBYTES, trace on/off, robot-map SECONDS|off, \
                 fault ID AT_NS|- DUR_NS|- KIND TARGET on|off [NAME=N], pause, pause-at NS, inspect QUERY, resume or quit",
            )?,
        }
        Ok(())
    }

    pub(super) fn poll_control(
        &mut self,
        out: &mut dyn Write,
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
