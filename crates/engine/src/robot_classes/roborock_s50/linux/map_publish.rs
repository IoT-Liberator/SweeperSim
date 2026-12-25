// SPDX-License-Identifier: Apache-2.0
//! The robot's own map, read from guest memory and worded for the apps.

use super::*;
use crate::host::{MAP_EMPTY, MAP_NONE, MAP_OK, MAP_UNREADABLE};

pub(super) struct MapDump {
    pub(super) dir: PathBuf,
    pub(super) every: u64,
    pub(super) next: u64,
}

impl MapDump {
    pub(super) fn from_env() -> Option<Self> {
        let dir = PathBuf::from(std::env::var_os("SWEEPERSIM_MAP_DUMP")?);
        let seconds = std::env::var("SWEEPERSIM_MAP_EVERY").ok().and_then(|s| s.parse::<f64>().ok());
        let every = (seconds.filter(|s| *s >= 0.001).unwrap_or(30.0) * HZ as f64) as u64;
        Some(Self { dir, every, next: every })
    }
}

/// What a run prints beyond the lines of the reference runs. Kept apart from
/// [`Config`], which the session host fills field by field. All of it is off
/// unless asked for, so a run that asks for nothing prints what it always did.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Publish {
    /// Print the robot's own map every this many virtual seconds
    /// (`--robot-map SECONDS`; the `robot-map` command changes it later).
    pub robot_map: Option<f64>,
    /// Write the slam-record file at this path (`--record-slam`), with the
    /// base name of the scene file for its header.
    pub record_slam: Option<(PathBuf, String)>,
    /// Print `SENSE` lines with the board's sensor view.
    pub board_view: bool,
    /// The pack's state of charge at time zero.
    pub battery_soc: Option<f64>,
}

/// `SECONDS` (0.1 to 3600) or `off`, for `--robot-map` and `robot-map`.
pub(crate) fn robot_map_period(text: &str) -> Result<Option<f64>, String> {
    if text == "off" {
        return Ok(None);
    }
    match text.parse::<f64>() {
        Ok(seconds) if (0.1..=3600.0).contains(&seconds) => Ok(Some(seconds)),
        _ => Err("robot-map SECONDS (0.1 to 3600) or off".into()),
    }
}

/// Side of the OEM application's square occupancy grid, in cells of 50 mm.
pub(super) const GRID: usize = 1024;

/// Offset of the path in `SharedMapInfo`; four bytes per point.
pub(super) const INFO_PATH: usize = 0x1c;

/// The room segmentation in `SharedMapInfo`: a validity byte, and a plane of
/// one byte per cell, laid out like the grid, the room number in its low five
/// bits (0: no room).
pub(super) const ROOMS_VALID: usize = 0x31da0;

pub(super) const ROOMS_PLANE: usize = 0x31db0;

/// The robot's own map on the run's output: the OEM application's grid and
/// the pose and path it believes in, read with [`LinuxHalf::guest_map_or_miss`],
/// which runs no guest instruction. Every line is timed by the virtual clock
/// alone, so two runs print the same lines. Per period:
///
/// `ROBOT_MAP_STATUS t=<s> state=<ok|empty|none|unreadable>[ file=<name>
/// reason=<word>]`, only when it differs from the last one printed. `ok`:
/// the map is read and has known cells; `empty`: read, no known cell yet;
/// `none`: the application has not made the file yet; `unreadable`: the
/// file could not be read now, `reason` being the reader's word (`kernel`,
/// `ambiguous`, `busy`, `swapped`, `corrupt`), or `size` for a file of the
/// wrong length. In a `none` or `unreadable` period nothing else is printed.
/// After `empty` a reader drops its grid, after `none` everything; after
/// `unreadable` it keeps what it has.
///
/// `ROBOT_MAP_GRID t=<s> x=<x0> y=<y0> w=<w> h=<h> cell_mm=50 size=1024
/// walls=<n> free=<n> rle=<base64>`, when the grid differs from the last one
/// printed: the smallest box of the 1024 x 1024 grid that holds every known
/// cell, row by row from row y0 up, each row from column x0. Cell (i, j)
/// covers x_mm in [(i - 512) * 50, (i - 511) * 50) and y_mm likewise, the
/// frame of the pose and the path. `rle` is standard base64 (padded) of one
/// byte per run of equal cells: the class in the top two bits (0 unknown,
/// 1 wall, 2 free, 3 any other value), the length minus one in the low six.
/// A run is 1 to 64 cells, a longer one takes several bytes, and runs go on
/// across rows. `walls` and `free` count those cells, as a check.
///
/// `ROBOT_MAP_ROOMS t=<s> x=<x0> y=<y0> w=<w> h=<h> cell_mm=50 size=1024
/// rooms=<n> cells=<n> rle=<base64>`, only while the application marks its
/// room segmentation valid, and when it differs from the last one printed.
/// The box holds every floor cell with a room number, in the grid's frame.
/// `rle` is standard base64 of two bytes per run of equal cells, row by row:
/// the room number (1 to 31, 0 none) and the length minus one. Cells the grid
/// holds unknown or wall carry 0. `rooms` counts the different numbers and
/// `cells` the cells that have one, as a check. When a segmentation that was
/// printed stops being valid: `ROBOT_MAP_ROOMS t=<s> rooms=0`. A run without
/// rooms prints none of these.
///
/// `ROBOT_MAP_POSE t=<s> valid=<0|1> x_mm=<i> y_mm=<i> yaw=<rad> path=<n>`:
/// the pose the application believes, in its map frame, and the number of
/// points in its path.
///
/// `ROBOT_MAP_PATH t=<s> from=<a> to=<b> pts=<x,y;x,y;...>`, when the path
/// changed: its points a..b, in millimetres. If the points before a are the
/// ones printed so far, a is how many there were; otherwise a is 0 and the
/// points replace all earlier ones (so also when the path got shorter). A
/// nonzero a that is not the reader's own count means a line was missed.
pub(super) struct RobotMap {
    pub(super) every: u64,
    pub(super) next: u64,
    /// The words of the last status printed.
    pub(super) status: String,
    /// The box and runs of the last grid printed.
    pub(super) grid: String,
    /// The path points printed so far, as the file holds them.
    pub(super) path: Vec<u8>,
    /// The words of the rooms last printed; empty while there are none.
    pub(super) rooms: String,
}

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

/// Side of a cell, m.
const CELL: f64 = 0.05;

impl MapRead {
    /// `read` as [`RobotMap::lines`] takes it.
    pub(super) fn of(ns: u64, read: &Result<(Vec<u8>, Vec<u8>), (&str, &str)>) -> Self {
        let mut map = Self { ns, status: MAP_UNREADABLE, why: String::new(), pose: None, grid: None, path: None };
        if let Err((_, reason)) = read {
            map.why = (*reason).into();
        }
        let (grid, info) = match read {
            Ok((grid, info)) if grid.len() == GRID * GRID && info.len() >= INFO_PATH => (grid, info),
            Err((_, "absent")) => return Self { status: MAP_NONE, ..map },
            _ => return map,
        };
        map.status = MAP_EMPTY;
        if let Some([x0, x1, y0, y1]) = known_box(grid) {
            map.status = MAP_OK;
            let segmented = info.get(ROOMS_VALID).is_some_and(|&valid| valid != 0);
            let plane = info.get(ROOMS_PLANE..ROOMS_PLANE + GRID * GRID).filter(|_| segmented);
            let cells = (y0..=y1)
                .flat_map(|y| (x0..=x1).map(move |x| y * GRID + x))
                .flat_map(|at| [class(grid[at]), plane.map_or(0, |plane| room(grid, plane, at))])
                .collect();
            let edge = |cell: usize| (cell as f64 - (GRID / 2) as f64) * CELL;
            let (width, height) = ((x1 - x0 + 1) as u32, (y1 - y0 + 1) as u32);
            map.grid = Some(MapGrid { left: edge(x0), bottom: edge(y0), cell: CELL, width, height, cells });
        }
        let (valid, [x, y], yaw, count) = believed(info);
        map.pose = Some((valid, [f64::from(x) / 1e3, f64::from(y) / 1e3, yaw]));
        let points = info[INFO_PATH..INFO_PATH + 4 * count].chunks_exact(4).map(point);
        map.path = Some(points.map(|[x, y]| [f64::from(x) / 1e3, f64::from(y) / 1e3]).collect());
        map
    }
}

/// The pose the application believes (valid, millimetres, radians) and the
/// number of points of its path.
fn believed(info: &[u8]) -> (bool, [i16; 2], f64, usize) {
    let half = |at: usize| i16::from_le_bytes([info[at], info[at + 1]]);
    let yaw = f32::from_le_bytes([info[8], info[9], info[10], info[11]]);
    let count = u32::from_le_bytes([info[0x18], info[0x19], info[0x1a], info[0x1b]]) as usize;
    (info[0] != 0, [half(4), half(6)], f64::from(yaw), count.min((info.len() - INFO_PATH) / 4))
}

/// A point of the path, mm.
fn point(bytes: &[u8]) -> [i16; 2] {
    [i16::from_le_bytes([bytes[0], bytes[1]]), i16::from_le_bytes([bytes[2], bytes[3]])]
}

/// The columns and rows of the first and last known cells: `[x0, x1, y0, y1]`.
fn known_box(grid: &[u8]) -> Option<[usize; 4]> {
    let (mut x0, mut x1, mut y0, mut y1) = (GRID, 0, GRID, 0);
    for (y, row) in grid.chunks_exact(GRID).enumerate() {
        if let (Some(first), Some(last)) = (row.iter().position(|&c| c != 0), row.iter().rposition(|&c| c != 0)) {
            (x0, x1, y0, y1) = (x0.min(first), x1.max(last), y0.min(y), y);
        }
    }
    (x0 != GRID).then_some([x0, x1, y0, y1])
}

/// 0 unknown, 1 wall, 2 free, 3 any other value of a grid cell.
fn class(cell: u8) -> u8 {
    match cell {
        0 => 0,
        1 => 1,
        255 => 2,
        _ => 3,
    }
}

/// The room of the floor cell `at`; 0 for none, and for what is not floor.
fn room(grid: &[u8], plane: &[u8], at: usize) -> u8 {
    if grid[at] > 1 { plane[at] & 31 } else { 0 }
}

/// Host time spent publishing the robot's map. Diagnostic only.
#[derive(Default)]
pub(super) struct PublishCost {
    pub(super) count: u64,
    pub(super) total: Duration,
    pub(super) peak: Duration,
}

impl RobotMap {
    pub(super) fn new(seconds: f64, now: u64) -> Self {
        let every = ((seconds * HZ as f64) as u64).max(1);
        let next = (now / every + 1) * every;
        Self { every, next, status: String::new(), grid: String::new(), path: Vec::new(), rooms: String::new() }
    }

    /// The lines of one period. `read` is the grid and the pose file, or the
    /// name of the file that could not be read and the reader's word.
    pub(super) fn lines(&mut self, at: f64, read: Result<(Vec<u8>, Vec<u8>), (&str, &str)>) -> Vec<String> {
        let mut lines = Vec::new();
        let mut status = |words: String, lines: &mut Vec<String>| {
            if words != self.status {
                lines.push(format!("ROBOT_MAP_STATUS t={at:.3} {words}"));
                self.status = words;
            }
        };
        let (grid, info) = match read {
            Ok((grid, info)) if grid.len() == GRID * GRID && info.len() >= INFO_PATH => (grid, info),
            Ok((grid, _)) => {
                let name = if grid.len() != GRID * GRID { "GridMap" } else { "SharedMapInfo" };
                status(format!("state=unreadable file={name} reason=size"), &mut lines);
                return lines;
            }
            Err((name, "absent")) => {
                status(format!("state=none file={name}"), &mut lines);
                self.grid.clear();
                self.path.clear();
                self.rooms.clear();
                return lines;
            }
            Err((name, word)) => {
                status(format!("state=unreadable file={name} reason={word}"), &mut lines);
                return lines;
            }
        };
        match encode_grid(&grid) {
            Some(cells) => {
                status("state=ok".into(), &mut lines);
                if cells != self.grid {
                    lines.push(format!("ROBOT_MAP_GRID t={at:.3} {cells}"));
                    self.grid = cells;
                }
            }
            None => {
                status("state=empty".into(), &mut lines);
                self.grid.clear();
                // A reader drops its rooms with the grid.
                self.rooms.clear();
            }
        }
        let segmented = info.get(ROOMS_VALID).is_some_and(|&valid| valid != 0);
        let rooms = info
            .get(ROOMS_PLANE..ROOMS_PLANE + GRID * GRID)
            .filter(|_| segmented)
            .and_then(|plane| encode_rooms(&grid, plane));
        match rooms {
            Some(words) if words != self.rooms => {
                lines.push(format!("ROBOT_MAP_ROOMS t={at:.3} {words}"));
                self.rooms = words;
            }
            None if !self.rooms.is_empty() => {
                lines.push(format!("ROBOT_MAP_ROOMS t={at:.3} rooms=0"));
                self.rooms.clear();
            }
            _ => {}
        }
        let (valid, [x, y], yaw, count) = believed(&info);
        lines.push(format!(
            "ROBOT_MAP_POSE t={at:.3} valid={} x_mm={} y_mm={} yaw={:.4} path={count}",
            u8::from(valid),
            x,
            y,
            yaw,
        ));
        let path = &info[INFO_PATH..INFO_PATH + 4 * count];
        if path != self.path.as_slice() {
            let from = if path.starts_with(&self.path) { self.path.len() / 4 } else { 0 };
            let mut line = format!("ROBOT_MAP_PATH t={at:.3} from={from} to={count} pts=");
            for (i, [x, y]) in path[4 * from..].chunks_exact(4).map(point).enumerate() {
                let _ = write!(line, "{}{x},{y}", if i == 0 { "" } else { ";" });
            }
            lines.push(line);
            self.path = path.to_vec();
        }
        lines
    }
}

/// The box of known cells of `grid` and its runs, as `ROBOT_MAP_GRID` words
/// them, or `None` while no cell is known.
pub(super) fn encode_grid(grid: &[u8]) -> Option<String> {
    let [x0, x1, y0, y1] = known_box(grid)?;
    let (mut walls, mut free) = (0usize, 0usize);
    let mut runs = Vec::new();
    let mut run: Option<(u8, u8)> = None;
    for y in y0..=y1 {
        for &cell in &grid[y * GRID + x0..=y * GRID + x1] {
            let class = class(cell);
            walls += usize::from(class == 1);
            free += usize::from(class == 2);
            run = match run {
                Some((same, length)) if same == class && length < 64 => Some((same, length + 1)),
                _ => {
                    if let Some((kind, length)) = run {
                        runs.push(kind << 6 | (length - 1));
                    }
                    Some((class, 1))
                }
            };
        }
    }
    if let Some((kind, length)) = run {
        runs.push(kind << 6 | (length - 1));
    }
    Some(format!(
        "x={x0} y={y0} w={} h={} cell_mm=50 size={GRID} walls={walls} free={free} rle={}",
        x1 - x0 + 1,
        y1 - y0 + 1,
        base64(&runs)
    ))
}

/// The floor cells of `grid` that `plane` gives a room, as `ROBOT_MAP_ROOMS`
/// words them, or `None` while no floor cell has one.
pub(super) fn encode_rooms(grid: &[u8], plane: &[u8]) -> Option<String> {
    let room = |i: usize| room(grid, plane, i);
    let (mut x0, mut x1, mut y0, mut y1) = (GRID, 0, GRID, 0);
    let (mut seen, mut cells) = (0u32, 0usize);
    for i in 0..grid.len() {
        let id = room(i);
        if id != 0 {
            let (x, y) = (i % GRID, i / GRID);
            (x0, x1, y0, y1) = (x0.min(x), x1.max(x), y0.min(y), y);
            seen |= 1 << id;
            cells += 1;
        }
    }
    if cells == 0 {
        return None;
    }
    let mut runs = Vec::new();
    let mut run: Option<(u8, usize)> = None;
    for y in y0..=y1 {
        for x in x0..=x1 {
            let id = room(y * GRID + x);
            run = match run {
                Some((same, length)) if same == id && length < 256 => Some((same, length + 1)),
                _ => {
                    if let Some((id, length)) = run {
                        runs.extend([id, (length - 1) as u8]);
                    }
                    Some((id, 1))
                }
            };
        }
    }
    if let Some((id, length)) = run {
        runs.extend([id, (length - 1) as u8]);
    }
    Some(format!(
        "x={x0} y={y0} w={} h={} cell_mm=50 size={GRID} rooms={} cells={cells} rle={}",
        x1 - x0 + 1,
        y1 - y0 + 1,
        seen.count_ones(),
        base64(&runs)
    ))
}

/// Standard base64 with padding.
pub(super) fn base64(bytes: &[u8]) -> String {
    const DIGITS: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut text = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for chunk in bytes.chunks(3) {
        let byte = |i: usize| u32::from(chunk.get(i).copied().unwrap_or(0));
        let n = byte(0) << 16 | byte(1) << 8 | byte(2);
        for i in 0..4 {
            text.push(if i <= chunk.len() { DIGITS[(n >> (18 - 6 * i)) as usize & 63] as char } else { '=' });
        }
    }
    text
}
