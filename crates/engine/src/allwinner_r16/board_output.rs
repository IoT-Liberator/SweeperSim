// SPDX-License-Identifier: Apache-2.0
//! What the board tells the host: maps, progress, console and totals.

use super::*;

impl Board {
    /// The OEM application's shared map `name` (`GridMap`, `SharedMapInfo`,
    /// ...) as it is in guest RAM now, found through the guest kernel's page
    /// cache or, failing that, through the table of the guest helper if the
    /// image runs one. `None` before the application has made the file. Only
    /// called between engine runs; reads RAM only.
    pub(super) fn guest_map(&mut self, name: &str) -> Option<Vec<u8>> {
        self.guest_map_or_miss(name).ok()
    }

    /// [`Self::guest_map`], or why the page cache had no copy when the
    /// helper's table had none either.
    pub(super) fn guest_map_or_miss(&mut self, name: &str) -> Result<Vec<u8>, Miss> {
        let ram = &self.chip.read(RAM.into(), RAM_SIZE).unwrap_or_default();
        let miss = match self.page_cache.read(ram, name) {
            Ok(bytes) => return Ok(bytes),
            Err(miss) => miss,
        };
        GuestMaps::refresh(&mut self.maps, ram).and_then(|maps| maps.read(ram, name)).ok_or(miss)
    }

    /// Prints the robot's map when a period of [`RobotMap`] has ended.
    pub(super) fn publish_robot_map(&mut self, out: &mut dyn Write) -> Result<(), String> {
        // A firmware library has no guest memory to read.
        if self.chip.registers().is_empty() { return Ok(()); }
        let now = self.ticks();
        let Some(map) = self.robot_map.as_mut().filter(|map| now >= map.next) else {
            return Ok(());
        };
        map.next = (now / map.every + 1) * map.every;
        let started = Instant::now();
        let read = match self.guest_map_or_miss("GridMap") {
            Err(miss) => Err(("GridMap", miss.word())),
            Ok(grid) => match self.guest_map_or_miss("SharedMapInfo") {
                Err(miss) => Err(("SharedMapInfo", miss.word())),
                Ok(info) => Ok((grid, info)),
            },
        };
        let Some(map) = self.robot_map.as_mut() else { return Ok(()) };
        for line in map.lines(now as f64 / HZ as f64, read) {
            say(out, line)?;
        }
        let cost = &mut self.robot_map_cost;
        let spent = started.elapsed();
        cost.count += 1;
        cost.total += spent;
        cost.peak = cost.peak.max(spent);
        Ok(())
    }

    /// Writes every map to the dump directory and words, per map, its size,
    /// inode, FNV-1a hash and where the pages were found. With the helper in
    /// the image, the walk's frames are checked against its table.
    pub(super) fn dump_maps(&mut self, out: &mut dyn Write) -> Result<(), String> {
        let now = self.ticks();
        let Some(dump) = self.map_dump.as_mut().filter(|dump| now >= dump.next) else {
            return Ok(());
        };
        dump.next = (now / dump.every + 1) * dump.every;
        let dir = dump.dir.clone();
        let at = now as f64 / HZ as f64;
        let started = Instant::now();
        let mut line = format!("MAP t={at:.3}");
        for name in NAMES {
            let bytes = self.guest_map(name);
            let ram = &self.chip.read(RAM.into(), RAM_SIZE).unwrap_or_default();
            let walked = self.page_cache.walk(ram, name);
            let region = GuestMaps::refresh(&mut self.maps, ram).and_then(|maps| maps.region(name));
            let (inode, source) = match (&walked, region) {
                (Ok(walked), table) => {
                    let check = match table {
                        None => "",
                        Some(r) if (r.bytes, r.inode, &r.frames) == (walked.bytes, walked.inode, &walked.frames) => {
                            "=table"
                        }
                        Some(_) => "!=table",
                    };
                    let resident = walked.resident();
                    (walked.inode, format!("walk{check}:{resident}/{}", walked.frames.len()))
                }
                (Err(miss), Some(r)) => (r.inode, format!("table:walk-{}", miss.word())),
                (Err(miss), None) => (0, format!("walk-{}", miss.word())),
            };
            let Some(bytes) = bytes else {
                let _ = write!(line, " {name}=-:{source}");
                continue;
            };
            // FNV-1a, so that two logs show whether two runs saw the same map.
            let hash = bytes.iter().fold(0xcbf2_9ce4_8422_2325u64, |hash, &byte| {
                (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
            });
            let _ = write!(line, " {name}={}@{inode}:{hash:016x}:{source}", bytes.len());
            let file = dir.join(format!("{name}-{:07.1}.bin", at));
            std::fs::write(&file, &bytes).map_err(|e| format!("{}: {e}", file.display()))?;
        }
        // The guest's own account at this exact virtual instant, as in `CORE`,
        // so that runs with and without the helper can be compared.
        let busy = self.chip.counters().counters.executed as f64 * QUANTUM as f64 / self.slice_bytes as f64 / HZ as f64;
        let idle = self.chip.counters().idle as f64 / HZ as f64;
        let _ = write!(line, " busy={busy:.6} idle={idle:.6} host_us={}", started.elapsed().as_micros());
        say(out, line)
    }

    pub(super) fn tail_has(&mut self, marker: &[u8]) -> bool {
        self.tail.make_contiguous().windows(marker.len()).any(|window| window == marker)
    }

    pub(super) fn progress(&mut self, out: &mut dyn Write) -> Result<(), String> {
        let gap = self.link.sample_sync(self.ticks());
        let status = self.chip.counters();
        let ipc = &self.chip.cost();
        let line = format!(
            "CORE pc={:08X} virtual={:.3} wall={:.2} irq={} svc={} tx={} mcu={} tlv7={} \
             sync_gap_us={gap:.3} sync_peak_us={:.3} idle={:.3} busy={:.3} \
             ipc_quanta={} ipc_wait={:.3} ipc_worker={:.3} ipc_saturated={}",
            status.pc,
            self.ticks as f64 / HZ as f64,
            self.start.elapsed().as_secs_f64(),
            status.counters.irq,
            status.counters.exceptions[2],
            status.counters.uart_tx[2],
            self.link.rx,
            self.link.reports,
            self.link.sync_peak_us,
            status.idle as f64 / HZ as f64,
            // Virtual seconds the guest CPU would need for the code it ran.
            status.counters.executed as f64 * QUANTUM as f64 / self.slice_bytes as f64 / HZ as f64,
            // Host seconds waiting on the worker, and the worker's own share.
            ipc.quanta,
            ipc.wait.as_secs_f64(),
            ipc.worker.as_secs_f64(),
            ipc.saturated,
        );
        say(out, line)
    }

    /// Move what the guest wrote to UART0 into the observer's console.
    pub(super) fn drain_uart0(&mut self, drained: bool, out: &mut dyn Write) -> Result<(), String> {
        if drained {
            say(out, "CONTROL_UART0 drained")?;
        }
        while let Some(byte) = self.console_out.pop_front() {
            if self.tail.len() == 512 {
                self.tail.pop_front();
            }
            self.tail.push_back(byte);
            self.lines.push(byte);
            if byte != b'\n' {
                self.echo.push(byte);
                if self.echo.len() < 4096 {
                    continue;
                }
            }
            let text = printable(&self.echo);
            self.echo.clear();
            say(out, format!("UART0 {text}"))?;
        }
        Ok(())
    }

    /// Scan complete console lines for milestones and guest faults.
    pub(super) fn console(&mut self, out: &mut dyn Write) -> Result<(), String> {
        let mut seen = 0;
        while let Some(length) = self.lines[seen..].iter().position(|&byte| byte == b'\n') {
            let text = printable(&self.lines[seen..seen + length]);
            let line = text.trim();
            seen += length + 1;
            for (i, marker) in MILESTONES.iter().enumerate() {
                if line.contains(marker) {
                    self.milestones |= 1 << i;
                }
            }
            if line.contains("Kernel panic") || line.contains("Oops:") {
                self.stop = Some(line.to_owned());
            }
            if milestone_line(line) {
                say(out, line)?;
            }
            if self.auto_clean && line == "APP_DONE" && !self.services && self.stop.is_none() {
                self.services = true;
                say(out, format!("EXPLORE_SERVICES_OK t_abs={:.3}s", self.seconds_now()))?;
            }
        }
        self.lines.drain(..seen);
        if self.lines.len() > 65_536 {
            // Not a text console any more; keep only what a marker could span.
            let keep = self.lines.len() - 512;
            self.lines.drain(..keep);
        }
        Ok(())
    }

    pub(super) fn totals(&mut self, out: &mut dyn Write) -> Result<(), String> {
        if let Some(line) = self.tap.flush(0) {
            say(out, line)?;
        }
        self.trace_linux(true, out)?;
        let svc = self.chip.counters().counters.exceptions[2];
        say(out, format!(
            "CPU IRQ={} SVC={svc} virtual={:.3}s wall={:.3}s",
            self.chip.counters().counters.irq,
            self.seconds_now(),
            self.start.elapsed().as_secs_f64(),
        ))
    }

    /// Account for the link even when the run failed.
    pub(super) fn summary(&mut self, out: &mut dyn Write) -> Result<(), String> {
        self.link.sample_sync(self.ticks());
        let link = &self.link;
        say(out, format!(
            "UART2 AP_TX={} MCU_TX={} pending={} AP_pending={} prelink={} version_CRC={} \
             TLV7={} resets={} RX_inactive={}",
            link.tx,
            link.rx,
            link.queue.len() + self.chip.waiting(self.points.mcu),
            self.ap_link.uart,
            link.startup,
            link.replies,
            link.reports,
            link.resets,
            link.inactive,
        ))?;
        let epoch = |ticks: u64| link.last.map_or("null".into(), |_| ticks.to_string());
        let mut clock = format!(
            "CLOCK {{\"pace\": \"{}\", \"ap_epoch_ticks\": {}, \"mcu_epoch_ticks\": {}, \
             \"mcu_committed_ticks\": {}, \"sync_gap_us\": {}, \"sync_peak_us\": {}, \
             \"startup\": \"MCU runs {MCU_BOOT} ticks (nominally 2.5 s) before link; elapsed \
             clocks start at the first AP link instant and actual MCU boot reply.\", \
             \"maximum\": \"Peak absolute elapsed-clock gap sampled at AP commits and peer \
             advances, including batching and WFI; prelink time excluded. Diagnostic only.\"",
            if self.realtime { "realtime" } else { "legacy" },
            epoch(link.ap_epoch),
            epoch(link.mcu_epoch),
            epoch(link.mcu_ticks),
            link.sync_gap_us,
            link.sync_peak_us,
        );
        if self.realtime {
            let _ = write!(clock, ", \"sleep_gap_peak_us\": {}", self.sleep_gap_peak_us);
        }
        clock.push('}');
        say(out, clock)?;
        // Host time only: how the worker was reached and what it cost.
        let ipc = self.chip.cost();
        let per_quantum = |total: std::time::Duration| total.as_secs_f64() * 1e6 / ipc.quanta.max(1) as f64;
        say(out, format!(
            "IPC {} quanta={} host_wait={:.3}s worker={:.3}s wait_per_quantum_us={:.2} \
             overhead_per_quantum_us={:.2} saturated={}",
            self.chip.describe(),
            ipc.quanta,
            ipc.wait.as_secs_f64(),
            ipc.worker.as_secs_f64(),
            per_quantum(ipc.wait),
            per_quantum(ipc.wait.saturating_sub(ipc.worker)),
            ipc.saturated,
        ))?;
        if !self.parallel {
            return Ok(());
        }
        // Host times vary from run to run; everything else on this line is
        // a function of virtual time.
        say(out, format!(
            "SYNC parallel slices={} with_ap_bytes={} caught_up={} ap_waited={:.3}s mcu_host={:.3}s",
            self.launched,
            self.fed,
            self.caught_up,
            self.waited.as_secs_f64(),
            self.mcu_host.as_secs_f64(),
        ))
    }
}
