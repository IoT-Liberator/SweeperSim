// SPDX-License-Identifier: Apache-2.0
//! What a robot's threads post beside its events: what an app draws and no
//! event carries. Kept only in a session an app reads; posting takes short
//! locks and waits for no reader that holds one long.

use super::{
    cloud::Cloud,
    derived_state::Driven,
    history::{History, Taken},
    lag::Lag,
    latest::Latest,
    rows::*,
};
use crate::{
    derived::{room_labels, PoseFit},
    scene::command::SceneSpec,
    sensors::lidar::Ray,
    tick,
};
use std::sync::{
    atomic::{AtomicBool, AtomicI64, Ordering::Relaxed},
    Mutex, MutexGuard,
};

fn merge(held: &mut Vec<RayRow>, rays: &[Ray], preview: bool, ns: impl Fn(u64) -> u64) -> bool {
    let mut changed = false;
    for ray in rays {
        let row = RayRow {
            ns: ns(ray.tick),
            bin: ray.bin as u32,
            preview: u32::from(preview),
            from: ray.origin,
            to: ray.end,
            metres: ray.distance,
            turns: ray.bend.turns,
            reserved: 0,
            path: ray.bend.places,
        };
        match held.binary_search_by_key(&row.bin, |held| held.bin) {
            Ok(i) if held[i].ns >= row.ns => continue,
            Ok(i) => held[i] = row,
            Err(i) => held.insert(i, row),
        }
        changed = true;
    }
    changed
}

/// Transfers and reports held for a reader that lags.
const PINS_HELD: usize = 1 << 18;
const REPORTS_HELD: usize = 1 << 14;
/// Points of path the robot has driven before its pose says anything.
const PATH_TO_PAIR: usize = 5;

/// A period's read of the robot's map as values.
pub(crate) struct MapRead {
    pub ns: u64,
    /// `host::MAP_*`.
    pub status: u32,
    /// Why it could not be read.
    pub why: String,
    /// Whether the application holds its pose valid, and the pose in m and rad.
    pub pose: Option<(bool, [f64; 3])>,
    pub grid: Option<MapGrid>,
    /// The path in metres.
    pub path: Option<Vec<[f64; 2]>>,
    /// Where the robot truly is as of this pose; none where the pose is read
    /// late and the fit looks the place up.
    pub truth: Option<[f64; 2]>,
    /// The map is another one: what was fitted says nothing of it.
    pub restarted: bool,
}

/// The box of known cells: its lower left corner and, for each cell row by row
/// from the lowest, its class and its room.
pub(crate) struct MapGrid {
    pub left: f64,
    pub bottom: f64,
    pub cell: f64,
    pub width: u32,
    pub height: u32,
    pub cells: Vec<u8>,
}

impl MapGrid {
    /// The box of the known cells of a grid of rooms unknown: `cells` row by
    /// row from the lowest, `width` to a row, the outer corner of the first at
    /// `origin`; `class` gives a cell's class, 0 for unknown. None while no
    /// cell is known.
    pub(crate) fn of_known(
        origin: [f64; 2],
        cell: f64,
        width: usize,
        cells: &[u8],
        class: impl Fn(u8) -> u8,
    ) -> Option<Self> {
        let (mut x0, mut x1, mut y0, mut y1) = (width, 0, 0, 0);
        for (y, row) in cells.chunks_exact(width).enumerate() {
            let first = row.iter().position(|&cell| class(cell) != 0);
            let last = row.iter().rposition(|&cell| class(cell) != 0);
            if let (Some(first), Some(last)) = (first, last) {
                y0 = if x0 == width { y } else { y0 };
                (x0, x1, y1) = (x0.min(first), x1.max(last), y);
            }
        }
        if x0 == width {
            return None;
        }
        let boxed = (y0..=y1).flat_map(|y| &cells[y * width + x0..=y * width + x1]);
        let corner = |axis: usize, cells: usize| origin[axis] + cells as f64 * cell;
        Some(Self {
            left: corner(0, x0),
            bottom: corner(1, y0),
            cell,
            width: (x1 - x0 + 1) as u32,
            height: (y1 - y0 + 1) as u32,
            cells: boxed.flat_map(|&cell| [class(cell), 0]).collect(),
        })
    }
}

impl MapRead {
    /// What is known at `ns` where neither the pose nor the cells are told:
    /// the state of the map alone.
    pub(crate) fn state(ns: u64, status: u32, why: &str) -> Self {
        Self {
            ns,
            status,
            why: why.into(),
            pose: None,
            grid: None,
            path: None,
            truth: None,
            restarted: false,
        }
    }
}

pub(crate) struct State {
    pins: History<PinRow>,
    reports: History<ReportRow>,
    /// The newest sample of every bearing, in their order.
    scan: Latest<Vec<RayRow>>,
    /// The scan is the turn drawn at a standstill.
    preview: bool,
    /// The believed map's fit to the scene.
    fit: PoseFit,
    /// How many events came before the latest placing of the robot.
    placed_at: u64,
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
    /// The tick of the body's clock at which the run began.
    began_at: AtomicI64,
    state: Mutex<State>,
    /// Apart from the rest: a reader copies much of it.
    cloud: Mutex<Cloud>,
}

impl Default for Posted {
    fn default() -> Self {
        let state = State {
            pins: History::new(PINS_HELD),
            reports: History::new(REPORTS_HELD),
            scan: Latest::default(),
            preview: false,
            fit: PoseFit::default(),
            placed_at: 0,
            head: MapHead::default(),
            map: Latest::default(),
            path: Latest::default(),
            mcu: Latest::default(),
            registers: Latest::default(),
            lag: Lag::default(),
            gap_ms: None,
            driven: None,
        };
        Self {
            kept: AtomicBool::new(false),
            began_at: AtomicI64::new(0),
            state: Mutex::new(state),
            cloud: Mutex::default(),
        }
    }
}

impl Posted {
    /// An app reads this session.
    pub(crate) fn keep(&self) {
        self.kept.store(true, Relaxed);
    }

    /// The body's clock read `tick` when the run began: a board's motion
    /// processor starts before the run does.
    pub(crate) fn run_began_at(&self, tick: i64) {
        self.began_at.store(tick, Relaxed);
    }

    /// The run's time, in nanoseconds, at a tick of the body's clock; none for
    /// a tick from before the run.
    pub(crate) fn since_start(&self, tick: u64) -> Option<u64> {
        let since = (tick as i64).checked_sub(self.began_at.load(Relaxed))?;
        u64::try_from(since).ok().map(tick::ns)
    }

    /// [`since_start`](Self::since_start), with what came before the run at its
    /// start.
    pub(crate) fn run_ns(&self, tick: u64) -> u64 {
        self.since_start(tick).unwrap_or(0)
    }

    pub(crate) fn is_kept(&self) -> bool {
        self.kept.load(Relaxed)
    }

    /// Whether what tracing adds is an event too. An app takes it from the
    /// rows and the text, so that its recording is the untraced run's.
    pub(crate) fn traced_events(&self) -> bool {
        !self.is_kept()
    }

    /// The state to post into, if anything is kept.
    fn kept(&self) -> Option<MutexGuard<'_, State>> {
        self.is_kept().then(|| self.lock())
    }

    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn cloud(&self) -> MutexGuard<'_, Cloud> {
        self.cloud.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Transfers as `[tick, number, value, reply]`, with `number` as the robot
    /// class numbers its pin channels.
    pub(crate) fn pins(&self, rows: &[[u64; 4]]) {
        let Some(mut state) = self.kept() else { return };
        for &[tick, number, value, reply] in rows {
            let row = PinRow {
                ns: self.run_ns(tick),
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

    /// Samples of the scanner: each replaces an older one of its bearing, and
    /// each echo goes into the cloud.
    pub(crate) fn scan(&self, rays: &[Ray]) {
        if self.is_kept() {
            self.cloud().add(rays);
        }
        let Some(mut state) = self.kept() else { return };
        if !rays.is_empty() && state.preview {
            state.preview = false;
            state.scan.set(Vec::new());
        }
        state
            .scan
            .update(|held| merge(held, rays, false, |tick| self.run_ns(tick)));
    }

    /// A full turn drawn while the turntable stands: the scan until it turns.
    pub(crate) fn preview(&self, rays: &[Ray]) {
        let Some(mut state) = self.kept() else { return };
        state.preview = true;
        let mut turn = Vec::new();
        merge(&mut turn, rays, true, |tick| self.run_ns(tick));
        state.scan.set(turn);
    }

    /// The scanner has stopped: there is no scan, but for a preview.
    pub(crate) fn no_scan(&self) {
        if let Some(mut state) = self.kept().filter(|state| !state.preview) {
            state.scan.set(Vec::new());
        }
    }

    /// The robot's own map as read now. What could not be read keeps what was,
    /// and what reads as it was is no change: the time alone is none.
    pub(crate) fn map(&self, read: &MapRead) {
        const HEAD: usize = std::mem::size_of::<MapHead>();
        let Some(mut state) = self.kept() else { return };
        let State {
            head,
            map,
            path,
            fit,
            ..
        } = &mut *state;
        let mut now = *head;
        now.status = read.status;
        now.why = text(&read.why);
        let points = read.path.as_deref();
        // A shorter path is another map's.
        if read.restarted || points.is_some_and(|points| points.len() < path.peek().len()) {
            fit.forget();
        }
        if let Some((valid, [x, y, yaw])) = read.pose {
            (now.pose_valid, now.x, now.y, now.yaw) = (u32::from(valid), x, y, yaw);
            if valid && points.is_some_and(|points| points.len() >= PATH_TO_PAIR) {
                let t = read.ns as f64 / 1e9;
                match read.truth {
                    Some(truth) => fit.add(t, [x, y], truth),
                    None => fit.pair(t, x, y),
                }
            }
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
        let solved = fit.fit();
        now.pairs = fit.pairs() as u32;
        now.fitted = u32::from(solved.is_some());
        let solved = solved.unwrap_or_default();
        (now.angle, now.tx, now.ty, now.rms, now.peak) =
            (solved.angle, solved.tx, solved.ty, solved.rms, solved.peak);
        map.update(|block| {
            let held = head.width as usize * head.height as usize * 2;
            let other_cells =
                cells.is_some_and(|cells| block.get(HEAD..HEAD + held) != Some(cells));
            if let Some(cells) = cells.filter(|_| other_cells) {
                let rooms: Vec<u8> = cells.chunks_exact(2).map(|cell| cell[1]).collect();
                let labels = room_labels(&rooms, now.width as usize);
                now.rooms = labels.len() as u32;
                now.ns = read.ns;
                block.clear();
                block.extend_from_slice(now.bytes());
                block.extend_from_slice(cells);
                for label in labels {
                    for v in [label.id, label.column, label.row, label.cells] {
                        block.extend(v.to_ne_bytes());
                    }
                }
            } else {
                now.rooms = head.rooms;
                if !block.is_empty() && (MapHead { ns: head.ns, ..now }) == *head {
                    return false;
                }
                now.ns = read.ns;
                block.resize(block.len().max(HEAD), 0);
                block[..HEAD].copy_from_slice(now.bytes());
            }
            *head = now;
            true
        });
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

    /// A run begins at `spec`'s start: sum its poses, of a robot of `radius`,
    /// into an empty cloud.
    pub(crate) fn follow(&self, spec: &SceneSpec, radius: f64) {
        if let Some(mut state) = self.kept() {
            self.cloud().clear();
            state.driven = Some(Driven::new(spec, radius));
        }
    }

    /// The robot truly is at `pose` (x, y, heading).
    pub(crate) fn drove(&self, ns: u64, pose: [f64; 3]) {
        let Some(mut state) = self.kept() else { return };
        state.fit.remember(ns as f64 / 1e9, pose[0], pose[1]);
        if let Some(driven) = state.driven.as_mut() {
            driven.to(ns, pose);
        }
    }

    /// The robot is put at `(x, y)`, which it did not drive to, after
    /// `events` events of the run.
    pub(crate) fn placed(&self, x: f64, y: f64, events: u64) {
        let Some(mut state) = self.kept() else { return };
        state.placed_at = events;
        if let Some(driven) = state.driven.as_mut() {
            driven.place(x, y);
        }
    }

    pub(super) fn placed_at(&self) -> u64 {
        self.lock().placed_at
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

    pub(crate) fn read_scan(&self, after: u64, out: &mut [RayRow]) -> Option<Taken> {
        self.lock().scan.read(after, out, Vec::as_slice)
    }

    pub(crate) fn read_cloud(&self, after: u64, out: &mut [CloudRow]) -> Option<Taken> {
        self.cloud().read(after, out)
    }

    pub(crate) fn read_map(&self, after: u64, out: &mut [u8]) -> Option<Taken> {
        self.lock().map.read(after, out, Vec::as_slice)
    }

    pub(crate) fn read_path(&self, after: u64, out: &mut [[f64; 2]]) -> Option<Taken> {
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

    #[test]
    fn a_row_carries_the_path_of_a_mirrored_ray() {
        let mut bend = crate::sensors::lidar::Bend::default();
        (bend.turns, bend.places[0], bend.places[1]) = (1, [2., 1., 0.1], [1.5, 2., 0.1]);
        let ray = Ray {
            tick: 0,
            bin: 7,
            origin: [1., 0., 0.1],
            end: [3., 2., 0.1],
            distance: 2.8,
            bend,
            blocked: false,
        };
        let mut held = Vec::new();
        merge(&mut held, &[ray], false, |tick| tick);
        assert_eq!(
            (held[0].turns, held[0].path, held[0].to),
            (1, bend.places, [3., 2., 0.1])
        );
    }

    /// The preview turn is a drawing, not light the run has seen.
    #[test]
    fn a_scan_goes_into_the_cloud_and_a_preview_does_not() {
        let posted = Posted::default();
        posted.keep();
        let ray = Ray {
            tick: 0,
            bin: 7,
            origin: [0., 0., 0.1],
            end: [1., 0., 0.1],
            distance: 1.0,
            bend: Default::default(),
            blocked: false,
        };
        let mut out = [CloudRow::default(); 4];
        posted.preview(&[ray]);
        assert_eq!(posted.read_cloud(0, &mut out).unwrap().count, 0);
        posted.scan(&[ray]);
        assert_eq!(posted.read_cloud(0, &mut out).unwrap().count, 1);
    }

    /// The believed map is the scene turned by a right angle and shifted;
    /// a shorter path is another map's.
    #[test]
    fn a_believed_map_is_fitted_to_the_scene() {
        let posted = Posted::default();
        posted.keep();
        let mut block = vec![0; 1 << 10];
        let read = |ns: u64, x: f64, y: f64, points: usize| MapRead {
            ns,
            status: MAP_OK,
            why: String::new(),
            pose: Some((true, [x, y, 0.0])),
            grid: None,
            path: Some(vec![[0.0; 2]; points]),
            truth: None,
            restarted: false,
        };
        // The robot drives along x at 0.5 m/s and tells, every two seconds,
        // where it believed itself 0.7 s before.
        let mut told = Vec::new();
        for step in 0..120u64 {
            posted.drove(step * 100_000_000, [0.05 * step as f64, 2.0, 0.0]);
            if step % 20 == 19 {
                let truly = 0.05 * (step as f64 - 7.0);
                posted.map(&read(step * 100_000_000, 1.0, 3.0 - truly, 5 + told.len()));
                told.push(step);
            }
        }
        assert!(posted.read_map(0, &mut block).unwrap().count >= 160);
        let head = posted.lock().head;
        assert_eq!((head.pairs, head.fitted), (6, 1));
        assert!(
            (head.angle - std::f64::consts::FRAC_PI_2).abs() < 1e-9 && (head.tx - 3.0).abs() < 1e-9,
            "{head:?}"
        );
        assert!((head.ty - 1.0).abs() < 1e-9 && head.rms < 1e-9, "{head:?}");
        posted.map(&read(13_000_000_000, 1.0, 1.0, 1));
        let head = posted.lock().head;
        assert_eq!((head.pairs, head.fitted), (0, 0));
    }

    #[test]
    fn a_map_read_again_keeps_its_revision() {
        let posted = Posted::default();
        posted.keep();
        let mut block = vec![0; 1 << 10];
        let read = |ns, cells: &[u8]| MapRead {
            ns,
            status: MAP_OK,
            why: String::new(),
            pose: Some((true, [1.0, 2.0, 0.5])),
            grid: Some(MapGrid {
                left: 0.0,
                bottom: 0.0,
                cell: 0.05,
                width: 1,
                height: 1,
                cells: cells.to_vec(),
            }),
            path: Some(vec![[1.0, 2.0]]),
            truth: None,
            restarted: false,
        };
        posted.map(&read(10, &[2, 0]));
        let first = posted.read_map(0, &mut block).unwrap();
        let path = posted.read_path(0, &mut [[0.0; 2]]).unwrap();
        posted.map(&read(20, &[2, 0]));
        assert_eq!(
            posted.read_map(first.next, &mut block).unwrap().next,
            first.next
        );
        assert_eq!(
            posted.read_path(path.next, &mut [[0.0; 2]]).unwrap().next,
            path.next
        );
        posted.map(&read(30, &[1, 0]));
        let changed = posted.read_map(first.next, &mut block).unwrap();
        assert_ne!(changed.next, first.next);
        assert_eq!(
            (&block[..8], &block[160..162]),
            (&30u64.to_ne_bytes()[..], &[1, 0][..])
        );
    }
}
