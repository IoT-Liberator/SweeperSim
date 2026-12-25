// SPDX-License-Identifier: Apache-2.0
//! What a robot's threads post beside its events: what an app draws and no
//! event carries. Kept only in a session an app reads; posting takes one short
//! lock and waits for no reader.

use super::{
    history::{History, Taken},
    lag::Lag,
    latest::Latest,
    rows::*,
};
use crate::{robot_classes::roborock_s50::linux::MapRead, sensors::lidar::Ray, tick};
use std::sync::{
    atomic::{AtomicBool, Ordering::Relaxed},
    Mutex, MutexGuard,
};

/// Transfers and reports held for a reader that lags.
const PINS_HELD: usize = 1 << 18;
const REPORTS_HELD: usize = 1 << 14;

pub(crate) struct State {
    pins: History<PinRow>,
    reports: History<ReportRow>,
    /// The newest sample of every bearing, in their order.
    scan: Latest<Vec<RayRow>>,
    head: MapHead,
    cells: Vec<u8>,
    /// The head and the cells, as bytes.
    map: Latest<Vec<u8>>,
    path: Latest<Vec<[f64; 2]>>,
    mcu: Latest<McuRow>,
    registers: Latest<Vec<ValueRow>>,
    lag: Lag,
    gap_ms: Option<f64>,
}

pub(crate) struct Posted {
    kept: AtomicBool,
    state: Mutex<State>,
}

impl Default for Posted {
    fn default() -> Self {
        let state = State {
            pins: History::new(PINS_HELD),
            reports: History::new(REPORTS_HELD),
            scan: Latest::default(),
            head: MapHead::default(),
            cells: Vec::new(),
            map: Latest::default(),
            path: Latest::default(),
            mcu: Latest::default(),
            registers: Latest::default(),
            lag: Lag::default(),
            gap_ms: None,
        };
        Self { kept: AtomicBool::new(false), state: Mutex::new(state) }
    }
}

impl Posted {
    /// An app reads this session.
    pub(crate) fn keep(&self) {
        self.kept.store(true, Relaxed);
    }

    pub(crate) fn is_kept(&self) -> bool {
        self.kept.load(Relaxed)
    }

    /// The state to post into, if anything is kept.
    fn kept(&self) -> Option<MutexGuard<'_, State>> {
        self.is_kept().then(|| self.lock())
    }

    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Transfers as `[tick, number, value, reply]`, with `number` as
    /// [`PIN_CHANNELS`](crate::robot_classes::roborock_s50::PIN_CHANNELS)
    /// counts them, and `ns` the time of a tick.
    pub(crate) fn pins(&self, rows: &[[u64; 4]], ns: impl Fn(u64) -> u64) {
        let Some(mut state) = self.kept() else { return };
        for &[tick, number, value, reply] in rows {
            let row = PinRow { ns: ns(tick), tick, channel: number as u32, value: value as u32, reply: reply as u32, reserved: 0 };
            state.pins.push(row);
        }
    }

    pub(crate) fn report(&self, row: ReportRow) {
        if let Some(mut state) = self.kept() {
            state.reports.push(row);
        }
    }

    /// Samples of the scanner: each replaces an older one of its bearing.
    pub(crate) fn scan(&self, rays: &[Ray]) {
        let Some(mut state) = self.kept() else { return };
        state.scan.update(|held| {
            let mut changed = false;
            for ray in rays {
                let row = RayRow {
                    ns: tick::ns(ray.tick),
                    bin: ray.bin as u32,
                    reserved: 0,
                    from: ray.origin,
                    to: ray.end,
                    metres: ray.distance,
                };
                match held.binary_search_by_key(&row.bin, |held| held.bin) {
                    Ok(i) if held[i].ns >= row.ns => continue,
                    Ok(i) => held[i] = row,
                    Err(i) => held.insert(i, row),
                }
                changed = true;
            }
            changed
        });
    }

    /// The scanner has stopped: there is no scan.
    pub(crate) fn no_scan(&self) {
        if let Some(mut state) = self.kept() {
            state.scan.set(Vec::new());
        }
    }

    /// The robot's own map as read now. What could not be read keeps what was.
    pub(crate) fn map(&self, read: &MapRead) {
        let Some(mut state) = self.kept() else { return };
        let State { head, cells, map, path, .. } = &mut *state;
        head.ns = read.ns;
        head.status = read.status;
        if let Some((valid, [x, y, yaw])) = read.pose {
            (head.pose_valid, head.x, head.y, head.yaw) = (u32::from(valid), x, y, yaw);
        }
        if let Some(grid) = &read.grid {
            (head.left, head.bottom, head.cell) = (grid.left, grid.bottom, grid.cell);
            (head.width, head.height) = (grid.width, grid.height);
            cells.clone_from(&grid.cells);
        }
        if matches!(read.status, MAP_EMPTY | MAP_NONE) {
            (head.width, head.height) = (0, 0);
            cells.clear();
        }
        if read.status == MAP_NONE {
            (head.pose_valid, head.x, head.y, head.yaw) = (0, 0.0, 0.0, 0.0);
            path.set(Vec::new());
        }
        if let Some(points) = &read.path {
            path.set(points.clone());
        }
        let mut block = head.bytes().to_vec();
        block.extend_from_slice(cells);
        map.set(block);
    }

    pub(crate) fn mcu(&self, row: McuRow, registers: Vec<ValueRow>) {
        let Some(mut state) = self.kept() else { return };
        state.mcu.set(row);
        state.registers.set(registers);
    }

    /// How far apart the two processors' clocks are now.
    pub(crate) fn gap(&self, ms: f64) {
        let Some(mut state) = self.kept() else { return };
        state.lag.observe(ms);
        state.gap_ms = Some(ms);
    }

    /// The gap between the processors' clocks and whether it lags, once told.
    pub(super) fn read_gap(&self) -> Option<(f64, bool)> {
        let state = self.lock();
        state.gap_ms.map(|gap| (gap, state.lag.lagging()))
    }

    /// The rows with their channels still numbered as they were posted.
    pub(super) fn read_pins(&self, after: u64, out: &mut [PinRow]) -> Option<Taken> {
        self.lock().pins.read(after, out)
    }

    pub(super) fn read_reports(&self, after: u64, out: &mut [ReportRow]) -> Option<Taken> {
        self.lock().reports.read(after, out)
    }

    pub(super) fn read_scan(&self, after: u64, out: &mut [RayRow]) -> Option<Taken> {
        self.lock().scan.read(after, out, Vec::as_slice)
    }

    pub(super) fn read_map(&self, after: u64, out: &mut [u8]) -> Option<Taken> {
        self.lock().map.read(after, out, Vec::as_slice)
    }

    pub(super) fn read_path(&self, after: u64, out: &mut [[f64; 2]]) -> Option<Taken> {
        self.lock().path.read(after, out, Vec::as_slice)
    }

    pub(super) fn read_mcu(&self, after: u64, out: &mut [McuRow]) -> Option<Taken> {
        self.lock().mcu.read(after, out, std::slice::from_ref)
    }

    pub(super) fn read_registers(&self, after: u64, out: &mut [ValueRow]) -> Option<Taken> {
        self.lock().registers.read(after, out, Vec::as_slice)
    }
}
