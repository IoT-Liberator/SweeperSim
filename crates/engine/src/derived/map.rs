// SPDX-License-Identifier: Apache-2.0
//! What the firmware believes against the truth: its poses and its map, both
//! given in its own frame, which begins at the robot's start pose.

use super::{walls, wrap, FloorPlan, Walls};

/// The firmware's own map, in its odometry frame.
#[derive(Clone, Debug)]
pub struct FirmwareMap {
    pub t_ms: f64,
    pub width: usize,
    pub height: usize,
    pub cell: f64,
    pub origin: [f64; 2],
    /// Rows bottom-up: `#` occupied, `.` free, anything else unknown.
    pub cells: Vec<u8>,
}

/// The most cells a map line may hold: one that the console takes whole.
pub const MAP_LINE_CELLS: usize = 1_000_000;

/// What a line of a firmware's console tells of its own beliefs.
#[derive(Clone, Debug)]
pub enum FirmwareLine {
    /// `@pose X Y YAW`, in the odometry frame.
    Pose([f64; 3]),
    /// `@map WIDTH HEIGHT CELL_M X0 Y0 CELLS`.
    Map(FirmwareMap),
    /// A map of more than [`MAP_LINE_CELLS`] cells.
    MapTooLarge,
}

/// What `line`, printed at `t_ms`, tells; nothing for any other line and for
/// one that is not whole.
pub fn firmware_line(t_ms: f64, line: &str) -> Option<FirmwareLine> {
    let mut words = line.split_ascii_whitespace();
    let kind = words.next()?;
    let mut number = || {
        words
            .next()
            .and_then(|w| w.parse::<f64>().ok())
            .filter(|v| v.is_finite())
    };
    match kind {
        "@pose" => Some(FirmwareLine::Pose([number()?, number()?, number()?])),
        "@map" => {
            let (w, h, cell) = (number()? as usize, number()? as usize, number()?);
            let origin = [number()?, number()?];
            if w.saturating_mul(h) > MAP_LINE_CELLS {
                return Some(FirmwareLine::MapTooLarge);
            }
            let cells = words.next()?.as_bytes();
            let whole = w * h == cells.len() && (0.005..=1.0).contains(&cell);
            whole.then(|| {
                FirmwareLine::Map(FirmwareMap {
                    t_ms,
                    width: w,
                    height: h,
                    cell,
                    origin,
                    cells: cells.to_vec(),
                })
            })
        }
        _ => None,
    }
}

/// A point of the frame that begins at `start`, in scene coordinates.
pub fn to_scene([sx, sy, yaw]: [f64; 3], x: f64, y: f64) -> [f64; 2] {
    let (s, c) = yaw.sin_cos();
    [sx + c * x - s * y, sy + s * x + c * y]
}

/// The distances of the reported poses from the true ones.
#[derive(Clone, Copy, Debug)]
pub struct PoseError {
    pub reports: usize,
    pub final_m: f64,
    pub rms_m: f64,
    pub max_m: f64,
    pub final_yaw_rad: f64,
}

/// `reports` are `(t_ms, [x, y, yaw])`; `truth_at` gives the true pose at a
/// time. None without a report.
pub fn pose_error(
    start: [f64; 3],
    reports: &[(f64, [f64; 3])],
    truth_at: impl Fn(f64) -> [f64; 3],
) -> Option<PoseError> {
    if reports.is_empty() {
        return None;
    }
    let (mut sum, mut max, mut last, mut yaw) = (0.0, 0.0f64, 0.0, 0.0);
    for (t, p) in reports {
        let truth = truth_at(*t);
        let at = to_scene(start, p[0], p[1]);
        last = (at[0] - truth[0]).hypot(at[1] - truth[1]);
        yaw = wrap(start[2] + p[2] - truth[2]).abs();
        sum += last * last;
        max = max.max(last);
    }
    Some(PoseError {
        reports: reports.len(),
        final_m: last,
        rms_m: (sum / reports.len() as f64).sqrt(),
        max_m: max,
        final_yaw_rad: yaw,
    })
}

/// Distances of the map's occupied cells from the true wall faces.
#[derive(Clone, Copy, Debug)]
pub struct WallError {
    pub rms_m: f64,
    pub p95_m: f64,
}

/// The map's walls after the rigid offset that fits them best: turned by
/// `offset[2]` about the start position, then shifted.
#[derive(Clone, Copy, Debug)]
pub struct Alignment {
    pub walls: WallError,
    pub offset: [f64; 3],
}

#[derive(Clone, Copy, Debug)]
pub struct MapError {
    pub known_cells: u64,
    /// Occupied cells that lie at a true wall, of all occupied cells.
    pub occupied_precision: Option<f64>,
    /// Free cells that lie on open floor, of all free cells.
    pub free_accuracy: Option<f64>,
    /// Wall cells beside floor the robot can reach that the map has, of all.
    pub wall_recall: Option<f64>,
    /// How near a wall an occupied cell must lie.
    pub tolerance_m: f64,
    /// None with too few occupied cells to fit.
    pub walls: Option<(WallError, Alignment)>,
}

/// `reachable` is the floor the robot's body can sweep, from
/// [`FloorPlan::reachable`].
pub fn map_error(
    floor: &FloorPlan,
    reachable: &[bool],
    map: &FirmwareMap,
    start: [f64; 3],
) -> MapError {
    // A truth wall within one truth cell (or one map cell) of a point.
    let reach = floor.cell.max(map.cell);
    let near_wall = |p: [f64; 2]| {
        [-1.0, 0.0, 1.0].iter().any(|dx| {
            [-1.0, 0.0, 1.0]
                .iter()
                .any(|dy| floor.at(p[0] + dx * reach, p[1] + dy * reach) == b'#')
        })
    };
    let (mut occupied, mut occupied_right, mut free, mut free_right, mut known) =
        (0u64, 0u64, 0u64, 0u64, 0u64);
    let mut marked = vec![false; floor.width * floor.height];
    let mut points = Vec::new();
    let spread = (reach / floor.cell).round() as i64;
    for j in 0..map.height {
        for i in 0..map.width {
            let c = map.cells[j * map.width + i];
            if c != b'#' && c != b'.' {
                continue;
            }
            known += 1;
            let p = to_scene(
                start,
                map.origin[0] + (i as f64 + 0.5) * map.cell,
                map.origin[1] + (j as f64 + 0.5) * map.cell,
            );
            if c == b'#' {
                points.push(p);
                occupied += 1;
                occupied_right += u64::from(near_wall(p));
                let (cx, cy) = (
                    (p[0] / floor.cell).floor() as i64,
                    (p[1] / floor.cell).floor() as i64,
                );
                for y in cy - spread..=cy + spread {
                    for x in cx - spread..=cx + spread {
                        if x >= 0
                            && y >= 0
                            && (x as usize) < floor.width
                            && (y as usize) < floor.height
                        {
                            marked[y as usize * floor.width + x as usize] = true;
                        }
                    }
                }
            } else {
                free += 1;
                free_right += u64::from(FloorPlan::open(floor.at(p[0], p[1])));
            }
        }
    }
    // Walls a robot could see: wall cells that border reachable floor.
    let w = floor.width;
    let (mut walls_seen, mut found) = (0u64, 0u64);
    for (index, cell) in floor.grid.iter().enumerate() {
        let (x, y) = (index % w, index / w);
        let borders = *cell == b'#'
            && [
                (x.wrapping_sub(1), y),
                (x + 1, y),
                (x, y.wrapping_sub(1)),
                (x, y + 1),
            ]
            .iter()
            .any(|&(i, j)| i < w && j < floor.height && reachable[j * w + i]);
        if borders {
            walls_seen += 1;
            found += u64::from(marked[index]);
        }
    }
    let ratio = |a: u64, b: u64| (b > 0).then(|| a as f64 / b as f64);
    let faces = Walls::new(floor);
    let fit = (points.len() >= walls::LEAST && !faces.is_empty()).then(|| {
        let pivot = [start[0], start[1]];
        let (rms_m, p95_m) = faces.error(&points);
        let mut offset = faces.align(&points, pivot);
        let mut fitted = faces.error(&walls::apply(&points, pivot, offset));
        // A fit that does not help is not reported.
        if fitted.0 > rms_m {
            (offset, fitted) = ([0.0; 3], (rms_m, p95_m));
        }
        (
            WallError { rms_m, p95_m },
            Alignment {
                walls: WallError {
                    rms_m: fitted.0,
                    p95_m: fitted.1,
                },
                offset,
            },
        )
    });
    MapError {
        known_cells: known,
        occupied_precision: ratio(occupied_right, occupied),
        free_accuracy: ratio(free_right, free),
        wall_recall: ratio(found, walls_seen),
        tolerance_m: reach,
        walls: fit,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_console_line_tells_a_pose_or_a_map() {
        let pose = |line| match firmware_line(0.0, line) {
            Some(FirmwareLine::Pose(p)) => Some(p),
            _ => None,
        };
        assert_eq!(pose("@pose 1.5 -2 0.25"), Some([1.5, -2.0, 0.25]));
        assert_eq!(
            (pose("@pose 1 2"), pose("@pose 1 2 nan"), pose("pose 1 2 3")),
            (None, None, None)
        );
        let Some(FirmwareLine::Map(map)) = firmware_line(7.0, "@map 3 2 0.1 -0.2 0.4 #.??.#")
        else {
            panic!()
        };
        assert_eq!(
            (map.t_ms, map.width, map.height, map.cell, map.origin),
            (7.0, 3, 2, 0.1, [-0.2, 0.4])
        );
        assert_eq!(map.cells, b"#.??.#");
        for line in [
            "@map 3 2 0.1 0 0 #.??",
            "@map 0 2 0.1 0 0",
            "@map 1 1 2.0 0 0 #",
            "@phase go",
        ] {
            assert!(firmware_line(0.0, line).is_none(), "{line}");
        }
        assert!(matches!(
            firmware_line(0.0, "@map 1001 1000 0.05 0 0 #"),
            Some(FirmwareLine::MapTooLarge)
        ));
    }
}
