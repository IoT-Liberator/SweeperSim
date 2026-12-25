// SPDX-License-Identifier: Apache-2.0
//! What a robot's threads post beside its events: what an app draws and no
//! event carries. Kept only in a session an app reads; posting takes one short
//! lock and waits for no reader.

use super::{
    derived_state::Driven,
    history::{History, Taken},
    lag::Lag,
    latest::Latest,
    rows::*,
};
use crate::{library_runner::engine::SceneSpec, robot_classes::roborock_s50::linux::MapRead, sensors::lidar::Ray, tick};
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
    /// The head and the cells, as bytes.
    map: Latest<Vec<u8>>,
    path: Latest<Vec<[f64; 2]>>,
    mcu: Latest<McuRow>,
    registers: Latest<Vec<ValueRow>>,
    lag: Lag,
    gap_ms: Option<f64>,
    /// What the true poses add up to, from the run's start.
    driven: Option<Driven>,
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
            map: Latest::default(),
            path: Latest::default(),
            mcu: Latest::default(),
            registers: Latest::default(),
            lag: Lag::default(),
            gap_ms: None,
            driven: None,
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
            let row = PinRow {
                ns: ns(tick),
                tick,
                channel: number as u32,
                value: value as u32,
                reply: reply as u32,
                tick_hz: tick::PER_SECOND as u32,
            };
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

    /// The robot's own map as read now. What could not be read keeps what was,
    /// and what reads as it was is no change: the time alone is none.
    pub(crate) fn map(&self, read: &MapRead) {
        const HEAD: usize = std::mem::size_of::<MapHead>();
        let Some(mut state) = self.kept() else { return };
        let State { head, map, path, .. } = &mut *state;
        let mut now = *head;
        now.status = read.status;
        if let Some((valid, [x, y, yaw])) = read.pose {
            (now.pose_valid, now.x, now.y, now.yaw) = (u32::from(valid), x, y, yaw);
        }
        if let Some(grid) = &read.grid {
            (now.left, now.bottom, now.cell) = (grid.left, grid.bottom, grid.cell);
            (now.width, now.height) = (grid.width, grid.height);
        }
        let mut cells = read.grid.as_ref().map(|grid| grid.cells.as_slice());
        if matches!(read.status, MAP_EMPTY | MAP_NONE) {
            (now.width, now.height) = (0, 0);
            cells = Some(&[]);
        }
        if read.status == MAP_NONE {
            (now.pose_valid, now.x, now.y, now.yaw) = (0, 0.0, 0.0, 0.0);
        }
        map.update(|block| {
            let other_cells = cells.is_some_and(|cells| block.get(HEAD..) != Some(cells));
            if !block.is_empty() && now == *head && !other_cells {
                return false;
            }
            now.ns = read.ns;
            *head = now;
            block.resize(block.len().max(HEAD), 0);
            block[..HEAD].copy_from_slice(head.bytes());
            if let Some(cells) = cells.filter(|_| other_cells) {
                block.truncate(HEAD);
                block.extend_from_slice(cells);
            }
            true
        });
        let none: &[[f64; 2]] = &[];
        let points = read.path.as_deref().or((read.status == MAP_NONE).then_some(none));
        if let Some(points) = points {
            path.update(|held| {
                let changed = held != points;
                if changed {
                    held.clear();
                    held.extend_from_slice(points);
                }
                changed
            });
        }
    }

    /// Sum the poses of a run that begins at `spec`'s start, of a robot of
    /// `radius`.
    pub(crate) fn follow(&self, spec: &SceneSpec, radius: f64) {
        if let Some(mut state) = self.kept() {
            state.driven = Some(Driven::new(spec, radius));
        }
    }

    /// The robot truly is at `pose` (x, y, heading).
    pub(crate) fn drove(&self, ns: u64, pose: [f64; 3]) {
        if let Some(driven) = self.kept().as_mut().and_then(|state| state.driven.as_mut()) {
            driven.to(ns, pose);
        }
    }

    /// The robot is put at `(x, y)`, which it did not drive to.
    pub(crate) fn placed(&self, x: f64, y: f64) {
        if let Some(driven) = self.kept().as_mut().and_then(|state| state.driven.as_mut()) {
            driven.place(x, y);
        }
    }

    /// Read the sums of the poses, once the run has begun.
    pub(super) fn driven<R>(&self, read: impl FnOnce(&mut Driven) -> R) -> Option<R> {
        self.lock().driven.as_mut().map(read)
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::robot_classes::roborock_s50::linux::MapGrid;

    #[test]
    fn a_map_read_again_keeps_its_revision() {
        let posted = Posted::default();
        posted.keep();
        let mut block = vec![0; 1 << 10];
        let read = |ns, cells: &[u8]| MapRead {
            ns,
            status: MAP_OK,
            pose: Some((true, [1.0, 2.0, 0.5])),
            grid: Some(MapGrid { left: 0.0, bottom: 0.0, cell: 0.05, width: 1, height: 1, cells: cells.to_vec() }),
            path: Some(vec![[1.0, 2.0]]),
        };
        posted.map(&read(10, &[2, 0]));
        let first = posted.read_map(0, &mut block).unwrap();
        let path = posted.read_path(0, &mut [[0.0; 2]]).unwrap();
        posted.map(&read(20, &[2, 0]));
        assert_eq!(posted.read_map(first.next, &mut block).unwrap().next, first.next);
        assert_eq!(posted.read_path(path.next, &mut [[0.0; 2]]).unwrap().next, path.next);
        posted.map(&read(30, &[1, 0]));
        let changed = posted.read_map(first.next, &mut block).unwrap();
        assert_ne!(changed.next, first.next);
        assert_eq!((&block[..8], &block[72..74]), (&30u64.to_ne_bytes()[..], &[1, 0][..]));
    }
}
