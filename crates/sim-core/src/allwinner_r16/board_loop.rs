// SPDX-License-Identifier: Apache-2.0
//! One scheduling slice of the application processor, and the loop over them.

use super::*;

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

    /// The guest PC sits right after a `WFI` (in the kernel's linear map).
    /// Only then may the next quantum be an idle step rather than a slice.
    pub(super) fn after_wfi(&self, pc: u32) -> bool {
        (LOWMEM + 4..LOWMEM + 0x80_0000).contains(&pc)
            && self.soc.ram().get((pc - LOWMEM - 4) as usize..(pc - LOWMEM) as usize) == Some(WFI.as_slice())
    }

    /// Run one quantum in the worker: receive FIFOs, interrupt lines, IRQ
    /// entry, then either the idle step after a `WFI` or a slice. In parallel
    /// mode the MCU starts on the interval as soon as it is known to be a
    /// slice: before the request when the PC is not after a `WFI` (IRQ entry
    /// cannot make it one), otherwise on the worker's published decision.
    pub(super) fn quantum(&mut self, step: u64, lines: u32, out: &mut dyn Write) -> Result<QuantumReply, String> {
        let certain = !self.after_wfi(self.soc.status().pc);
        if self.parallel && certain {
            // From here to the next slice boundary both processors run.
            self.launch()?;
        }
        let ask = self.parallel && !certain;
        self.soc.begin(&QuantumRequest {
            step,
            wake_limit: self.target.unwrap_or(u64::MAX),
            flags: (if ask { NOTIFY_DECISION } else { 0 })
                | (if self.linux_tap.on { TRACE_POWER_BUS } else { 0 })
                | (if self.trace_qmc { TRACE_QMC_READ } else { 0 }),
            rx_line_mask: lines,
            compass_ut_bits: self.compass.fields,
        })?;
        if ask && self.soc.decision()? == Some(path::SLICE) {
            self.launch()?;
        }
        let reply = self.soc.finish()?;
        // A parallel launch already committed the peer to the next boundary.
        // Match that actual lead (possibly a shortened slice) on both wires.
        let phase = self.link.last.unwrap_or(0).saturating_sub(self.ticks);
        self.ticks = reply.status.ticks;
        for event in self.soc.sent() {
            match (event.kind, event.port) {
                (UART_TX, 0) => {
                    self.console_out.push_back(event.value as u8);
                    self.linux_tap.uart0(false, event.tick, event.value as u8);
                }
                (UART_TX, 2) | (MCU_IDLE, 13) => self.ap_link.push(*event, phase),
                (QMC_READ, _) if self.trace_qmc => self.peer.compass(*event)?,
                (ARISC_SERVICE | ARISC_OVERFLOW | GUEST_POWER, _) => {
                    if let Some(reason) = board_notice(out, event)? {
                        self.stop = Some(reason);
                    }
                }
                _ => self.linux_tap.peripheral(event),
            }
        }
        self.drain_uart0(reply.status.uart0_drained != 0, out)?;
        let cause: Vec<String> = [reply.run_error(), reply.fault()].into_iter().flatten().collect();
        if !cause.is_empty() {
            return Err(format!("{} PC={:08x}", cause.join(": "), reply.status.pc));
        }
        Ok(reply)
    }

    pub(super) fn explore(
        &mut self,
        out: &mut dyn Write,
        control: &mut dyn FnMut() -> Option<String>,
    ) -> Result<(), String> {
        let manual = !self.auto_clean;
        let mut next_update = Instant::now();
        // A wall-clock wait after an idle jump is settled only once the MCU
        // has caught up with it.
        let mut deferred = false;
        self.start = next_update;
        self.pace_wall = next_update;
        self.pace_ticks = self.ticks();
        // What the observer asked for before the start holds from the first tick.
        self.poll_control(out, control)?;

        while !self.quit && self.stop.is_none() {
            let wall = Instant::now();
            if wall >= next_update {
                self.progress(out)?;
                next_update = wall + Duration::from_millis(350);
            }
            self.dump_maps(out)?;
            if self.klog.as_ref().is_some_and(|klog| self.ticks() >= klog.at) {
                let klog = self.klog.take().expect("checked");
                for line in klog.lines(self.soc.ram()) {
                    say(out, format!("KLOG {line}"))?;
                }
            }
            self.publish_robot_map(out)?;
            if let Some(target) = self.target {
                if (manual || self.services) && self.ticks() >= target {
                    break;
                }
            }

            self.apply_faults(out)?;
            if self.pause_at.is_some_and(|at| self.ticks() >= at) {
                self.pause_at = None;
                say(out, format!("CONTROL_DEADLINE ticks={}", self.ticks()))?;
                self.command("pause", out)?;
                self.poll_control(out, control)?;
                continue;
            }

            // One slice of AP time, landing exactly on the scheduled key press.
            // The worker adds the same step when the quantum starts.
            let scheduled = self.auto_clean && self.clean.is_none();
            let step = self.next_step();
            self.ticks += step;
            if scheduled && self.link.last.is_some() && self.ticks() >= CLEAN_AT {
                self.press_clean(out)?;
            }

            // UARTs 0 and 1 raise their receive line whenever the guest
            // enabled it and data waits; UART2 only once the link is in use.
            let mut lines = 0b011;
            if manual
                || self.link.last.is_some()
                || self.tail_has(b"MCU_READY")
                || self.ap_link.uart != 0
            {
                lines |= 0b100;
                self.advance_peer(false, out)?;
                if deferred {
                    self.commit_clock(false);
                    deferred = false;
                }
                if self.soc.status().ier[2] & 1 != 0 {
                    while self.soc.fifo_len(2) < 32 {
                        let Some(byte) = self.link.next_byte() else { break };
                        self.soc.queue_rx(2, byte);
                        if let Some(slam) = self.slam.as_mut() {
                            slam.mcu_byte(self.ticks - step, byte);
                        }
                    }
                }
            }

            self.poll_control(out, control)?;
            if self.quit {
                break;
            }

            // Frames exist only while the turntable turns, so the port needs
            // no gate of its own beyond the guest's receive interrupt.
            if self.soc.status().ier[1] & 1 != 0 {
                while self.soc.fifo_len(1) < 16 {
                    let Some(byte) = self.scene.frames.pop_front() else { break };
                    self.soc.queue_rx(1, byte);
                    self.linux_tap.scanner(self.ticks - step, step, byte);
                    if let Some(slam) = self.slam.as_mut() {
                        slam.lds_byte(self.ticks - step, byte, Epochs { ap: self.link.ap_epoch, mcu: self.link.mcu_epoch });
                    }
                }
            }

            let reply = self.quantum(step, lines, out)?;
            if reply.path == path::IDLE {
                if self.realtime && self.link.last.is_some() && reply.idle_jump > 0 {
                    deferred = true;
                }
                self.commit_clock(deferred);
                continue;
            }
            self.commit_clock(false);
            self.console(out)?;
        }

        let landed = self.collect(out);
        if let Some(stop) = self.stop.take() {
            return Err(format!("{stop} PC={:08x}", self.soc.status().pc));
        }
        landed?;
        if manual || self.quit {
            self.totals(out)?;
            return self.progress(out);
        }
        self.progress(out)?;
        say(out, format!(
            "LIDAR_FINAL sent={} skipped={} rays={}",
            self.scene.sent, self.scene.skipped, self.scene.pose_rays
        ))?;
        self.totals(out)?;
        self.progress(out)?;
        if self.seconds.is_some_and(|s| s >= 120.0) && self.clean.is_none() {
            return Err("the Start/Clean press at 120 s was never sent".into());
        }
        if self.clean != Some(true) {
            let error = self.clean_error.as_deref().map_or("None".into(), |e| format!("'{e}'"));
            return say(out, format!("R16_UNRESOLVED explore btn_error={error}"));
        }
        let missing = (0..MILESTONES.len()).find(|i| self.milestones & (1 << i) == 0);
        if let Some(missing) = missing.filter(|_| self.scripted) {
            return Err(format!("Missing milestone {}", MILESTONES[missing]));
        }
        say(out, "R16_OK explore")
    }
}
