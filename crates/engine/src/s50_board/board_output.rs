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

    /// Reports the robot's map when a period of [`RobotMap`] has ended.
    pub(super) fn publish_robot_map(&mut self, out: &mut Listener) -> Result<(), String> {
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
            self.tell(out, Report::RobotMap(line))?;
        }
        let cost = &mut self.robot_map_cost;
        let spent = started.elapsed();
        cost.count += 1;
        cost.total += spent;
        cost.peak = cost.peak.max(spent);
        Ok(())
    }

    /// Writes every map to the dump directory and reports, per map, its size,
    /// inode, FNV-1a hash and where the pages were found. With the helper in
    /// the image, the walk's frames are checked against its table.
    pub(super) fn dump_maps(&mut self, out: &mut Listener) -> Result<(), String> {
        let now = self.ticks();
        let Some(dump) = self.map_dump.as_mut().filter(|dump| now >= dump.next) else {
            return Ok(());
        };
        dump.next = (now / dump.every + 1) * dump.every;
        let dir = dump.dir.clone();
        let at = now as f64 / HZ as f64;
        let started = Instant::now();
        let mut files = Vec::new();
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
                files.push(MapFile { name, found: None, source });
                continue;
            };
            // FNV-1a, so that two logs show whether two runs saw the same map.
            let hash = bytes.iter().fold(0xcbf2_9ce4_8422_2325u64, |hash, &byte| {
                (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
            });
            files.push(MapFile { name, found: Some((bytes.len(), inode, hash)), source });
            let file = dir.join(format!("{name}-{:07.1}.bin", at));
            std::fs::write(&file, &bytes).map_err(|e| format!("{}: {e}", file.display()))?;
        }
        // The guest's own account at this exact virtual instant, as in `CORE`,
        // so that runs with and without the helper can be compared.
        let maps = Maps {
            at,
            files,
            busy_s: self.chip.counters().counters.executed as f64 * QUANTUM as f64 / self.slice_bytes as f64 / HZ as f64,
            idle_s: self.chip.counters().idle as f64 / HZ as f64,
            host_us: started.elapsed().as_micros(),
        };
        self.tell(out, Report::Maps(Box::new(maps)))
    }

    pub(super) fn tail_has(&mut self, marker: &[u8]) -> bool {
        self.tail.make_contiguous().windows(marker.len()).any(|window| window == marker)
    }

    pub(super) fn progress(&mut self, out: &mut Listener) -> Result<(), String> {
        let sync_gap_us = self.link.sample_sync(self.ticks());
        let status = self.chip.counters();
        let ipc = &self.chip.cost();
        let progress = Progress {
            pc: status.pc,
            ap_ticks: self.ticks,
            wall_s: self.start.elapsed().as_secs_f64(),
            irq: status.counters.irq,
            svc: status.counters.exceptions[2],
            uart2_tx: status.counters.uart_tx[2],
            mcu_rx: self.link.rx,
            tlv7: self.link.reports,
            sync_gap_us,
            sync_peak_us: self.link.sync_peak_us,
            idle_s: status.idle as f64 / HZ as f64,
            // Virtual seconds the guest CPU would need for the code it ran.
            busy_s: status.counters.executed as f64 * QUANTUM as f64 / self.slice_bytes as f64 / HZ as f64,
            // Host seconds waiting on the worker, and the worker's own share.
            quanta: ipc.quanta,
            wait_s: ipc.wait.as_secs_f64(),
            worker_s: ipc.worker.as_secs_f64(),
            saturated: ipc.saturated,
        };
        self.tell(out, Report::Progress(Box::new(progress)))
    }

    /// Move what the guest wrote to UART0 into the observer's console.
    pub(super) fn drain_uart0(&mut self, drained: bool, out: &mut Listener) -> Result<(), String> {
        if drained {
            self.tell(out, Report::Uart0Drained)?;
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
            self.tell(out, Report::Console(text))?;
        }
        Ok(())
    }

    /// Scan complete console lines for milestones and guest faults.
    pub(super) fn console(&mut self, out: &mut Listener) -> Result<(), String> {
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
                self.tell(out, Report::Milestone(line.to_owned()))?;
            }
            if self.auto_clean && line == "APP_DONE" && !self.services && self.stop.is_none() {
                self.services = true;
                let at = self.seconds_now();
                self.tell(out, Report::ServicesUp { at })?;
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

    pub(super) fn totals(&mut self, out: &mut Listener) -> Result<(), String> {
        if let Some(events) = self.tap.flush(0) {
            self.tell(out, events)?;
        }
        self.trace_linux(true, out)?;
        let totals = Report::CpuTotals {
            irq: self.chip.counters().counters.irq,
            svc: self.chip.counters().counters.exceptions[2],
            virtual_s: self.seconds_now(),
            wall_s: self.start.elapsed().as_secs_f64(),
        };
        self.tell(out, totals)
    }

    /// Account for the link even when the run failed.
    pub(super) fn summary(&mut self, out: &mut Listener) -> Result<(), String> {
        self.link.sample_sync(self.ticks());
        let link = &self.link;
        let totals = LinkTotals {
            ap_tx: link.tx,
            mcu_tx: link.rx,
            pending: link.queue.len() + self.chip.waiting(self.points.mcu),
            ap_pending: self.ap_link.uart,
            prelink: link.startup,
            version_crc: link.replies,
            tlv7: link.reports,
            resets: link.resets,
            rx_inactive: link.inactive,
        };
        let clocks = Clocks {
            realtime: self.realtime,
            epochs: link.last.map(|_| (link.ap_epoch, link.mcu_epoch, link.mcu_ticks)),
            sync_gap_us: link.sync_gap_us,
            sync_peak_us: link.sync_peak_us,
            sleep_gap_peak_us: self.sleep_gap_peak_us,
        };
        self.tell(out, Report::LinkTotals(totals))?;
        self.tell(out, Report::ClockTotals(clocks))?;
        // Host time only: how the worker was reached and what it cost.
        let ipc = self.chip.cost();
        let worker = WorkerTotals {
            describe: self.chip.describe(),
            quanta: ipc.quanta,
            wait: ipc.wait,
            worker: ipc.worker,
            saturated: ipc.saturated,
        };
        self.tell(out, Report::Worker(Box::new(worker)))?;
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
        self.tell(out, coupling)
    }

    /// Tell the listener, at the board's present time.
    pub(super) fn tell(&self, out: &mut Listener, report: Report) -> Result<(), String> {
        out(self.ticks, report)
    }
}
