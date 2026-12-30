// SPDX-License-Identifier: Apache-2.0
//! Scene builder: turns the 2D occupancy grid of `lidar.rs` into a short list
//! of 3D boxes for a rigid-body engine. Pure geometry, no physics dependency.
//!
//! Coordinates are MAP coordinates in metres (+X right, +Y up, cell (i, j)
//! covers [i*cell, (i+1)*cell] x [j*cell, (j+1)*cell], rows bottom-up). Z is
//! up and the floor surface is z = 0. Mapping into the robot's world frame is
//! a rigid transform applied afterwards by `Scene::to_world`.
//!
//! Mechanical and optical properties are deliberately not mixed here: a slab
//! only carries its mechanical role (`Kind`). Optics stay in the grid that the
//! LiDAR reads. New roles (carpet, threshold, other friction) are added as
//! further `Kind` variants without touching the cover or the stair cut.

use sweepersim_error::Error;
use std::f64::consts::TAU;

/// Uniform field in scene axes (+Z up), in microtesla. Keep full precision
/// through the scene command, the run banner and the recording header.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagneticField(pub(crate) [f64; 3]);

impl std::str::FromStr for MagneticField {
    type Err = Error;

    fn from_str(text: &str) -> Result<Self, Error> {
        let bad = "magneticFieldUt expects three finite components X,Y,Z in microtesla";
        let mut parts = text.split(',');
        let mut xyz = [0.0; 3];
        for component in &mut xyz {
            *component = parts.next().and_then(|v| v.trim().parse::<f64>().ok())
                .filter(|v| v.is_finite()).ok_or_else(|| Error::damaged(bad))?;
        }
        if parts.next().is_some() {
            return Err(Error::damaged(bad));
        }
        Ok(Self(xyz))
    }
}

impl std::fmt::Display for MagneticField {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let [x, y, z] = self.0;
        write!(f, "{x},{y},{z}")
    }
}

/// What a box is, mechanically.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Occupied cell (`#`).
    Wall,
    /// Unmapped space (`?`) and the one-cell frame around the grid. Acts as an
    /// invisible wall so the robot cannot leave the known map.
    Unknown,
    /// Walkable floor; zone 0 is `.`, zones 1..=10 are `A`..`J`. Each zone can
    /// later get its own friction.
    Floor { zone: u8 },
    /// Lowered surface under the stair edge strip.
    Pit,
}

/// An axis-aligned box in its own frame, rotated by `yaw` about +Z around its
/// centre. In map coordinates `yaw` is 0.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slab {
    pub center: [f64; 3],
    pub half: [f64; 3],
    pub yaw: f64,
    pub kind: Kind,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Scene {
    pub slabs: Vec<Slab>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Options {
    pub wall_height: f64,
    pub pit_depth: f64,
    pub floor_thickness: f64,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            wall_height: 0.5,
            pit_depth: 0.18,
            floor_thickness: 0.1,
        }
    }
}

/// Depth of the region without floor beyond a stair edge. This repeats the
/// private `TREAD` of `bench/switch_inputs.rs`; the stair tests compare both.
const TREAD: f64 = 0.30;
/// Width of the columns used to cut a slanted strip out of the floor. A
/// column is sampled at its middle, so the cut is off by at most half of this
/// times the boundary slope (<= 1 by the choice of the slicing axis).
const RESOLUTION: f64 = 0.005;
/// An edge whose direction has a component below this is treated as aligned
/// with an axis and cut exactly.
const AXIS_TOLERANCE: f64 = 1e-9;

/// Half extent of the open floor, m: wider than any run.
const OPEN: f64 = 500.0;

/// Axis-aligned rectangle [x0, y0, x1, y1] in metres.
type Rect = [f64; 4];

/// The floor at z = 0 as one open plane with a hole for the stair pit, and
/// the pit below it, in map coordinates. The pit is the region `build`
/// cuts out for the same edge, exactly, also for a slanted edge: every box
/// is aligned with the edge. A wheel rolling over a seam between coplanar
/// boxes is jolted, so this floor has seams only on the far side of the
/// pit and beyond its ends, where the robot does not drive. The floor
/// slabs are zone 0.
pub fn open_floor(edge: [f64; 4], options: Options) -> Result<Vec<Slab>, Error> {
    let [ax, ay, bx, by] = edge;
    let length = (bx - ax).hypot(by - ay);
    if !edge.iter().all(|c| c.is_finite()) || !(length > 1e-9) {
        return Err(Error::damaged("Degenerate stair edge"));
    }
    // Along the edge and toward the pit, as `contact::unsupported` has it.
    let (u, n) = (
        [(bx - ax) / length, (by - ay) / length],
        [(by - ay) / length, -(bx - ax) / length],
    );
    let yaw = u[1].atan2(u[0]);
    let piece = |[s0, d0, s1, d1]: Rect, (zc, zh): (f64, f64), kind| {
        let (s, d) = ((s0 + s1) / 2.0, (d0 + d1) / 2.0);
        Slab {
            center: [ax + s * u[0] + d * n[0], ay + s * u[1] + d * n[1], zc],
            half: [(s1 - s0) / 2.0, (d1 - d0) / 2.0, zh],
            yaw,
            kind,
        }
    };
    let floor = (-options.floor_thickness / 2.0, options.floor_thickness / 2.0);
    let pit = (
        -options.pit_depth - options.floor_thickness / 2.0,
        options.floor_thickness / 2.0,
    );
    let kind = Kind::Floor { zone: 0 };
    Ok(vec![
        // The robot's side of the edge, then the far side, then both ends.
        piece([-OPEN, -OPEN, OPEN, 0.0], floor, kind),
        piece([-OPEN, TREAD, OPEN, OPEN], floor, kind),
        piece([-OPEN, 0.0, 0.0, TREAD], floor, kind),
        piece([length, 0.0, OPEN, TREAD], floor, kind),
        piece([0.0, 0.0, length, TREAD], pit, Kind::Pit),
    ])
}

/// Build the scene from a grid of `width` x `height` cells, bottom-up rows.
pub fn build(
    width: usize,
    height: usize,
    cell: f64,
    grid: &[u8],
    edge: Option<[f64; 4]>,
    options: Options,
) -> Result<Scene, Error> {
    if width == 0 || height == 0 || width.checked_mul(height) != Some(grid.len()) {
        return Err(Error::damaged("Scene grid dimensions do not match its cell count"));
    }
    if !grid
        .iter()
        .all(|c| matches!(c, b'#' | b'?' | b'.' | b'A'..=b'J'))
    {
        return Err(Error::damaged("Unknown scene grid symbol"));
    }
    if cell <= 0.0 || !cell.is_finite() {
        return Err(Error::damaged("Invalid scene resolution"));
    }
    let positive = |v: f64| v > 0.0 && v.is_finite();
    if !(positive(options.wall_height)
        && positive(options.pit_depth)
        && positive(options.floor_thickness))
    {
        return Err(Error::damaged("Invalid scene options"));
    }
    let strip = match edge {
        Some(e) => Some(Strip::new(e, [width as f64 * cell, height as f64 * cell])?),
        None => None,
    };

    // One label per cell: 0 = nothing, 1 = wall, 2 = unknown, 3 + zone = floor.
    let labels: Vec<u8> = grid
        .iter()
        .map(|c| match c {
            b'#' => 1,
            b'?' => 2,
            b'.' => 3,
            z => 3 + (z - b'A' + 1),
        })
        .collect();

    let mut slabs = Vec::new();
    let to_m = |r: [isize; 4]| -> Rect { r.map(|v| v as f64 * cell) };
    let wall_z = (options.wall_height / 2.0, options.wall_height / 2.0);
    for (r, label) in cover(width, height, labels) {
        let rect = to_m(r);
        match label {
            1 => slabs.push(slab(rect, wall_z, Kind::Wall)),
            2 => slabs.push(slab(rect, wall_z, Kind::Unknown)),
            l => {
                let kind = Kind::Floor { zone: l - 3 };
                let z = (
                    -options.floor_thickness / 2.0,
                    options.floor_thickness / 2.0,
                );
                match &strip {
                    Some(s) => slabs.extend(s.cut(rect).into_iter().map(|p| slab(p, z, kind))),
                    None => slabs.push(slab(rect, z, kind)),
                }
            }
        }
    }

    // One-cell frame around the grid: four rectangles, corners in the top and
    // bottom ones.
    let (w, h) = (width as isize, height as isize);
    for r in [
        [-1, -1, w + 1, 0],
        [-1, h, w + 1, h + 1],
        [-1, 0, 0, h],
        [w, 0, w + 1, h],
    ] {
        slabs.push(slab(to_m(r), wall_z, Kind::Unknown));
    }

    if let Some(s) = &strip {
        let z = (
            -options.pit_depth - options.floor_thickness / 2.0,
            options.floor_thickness / 2.0,
        );
        slabs.extend(s.region().into_iter().map(|p| slab(p, z, Kind::Pit)));
    }
    Ok(Scene { slabs })
}

/// A box over `rect` whose vertical centre and half height are `z`.
fn slab(rect: Rect, (zc, zh): (f64, f64), kind: Kind) -> Slab {
    let [x0, y0, x1, y1] = rect;
    Slab {
        center: [(x0 + x1) / 2.0, (y0 + y1) / 2.0, zc],
        half: [(x1 - x0) / 2.0, (y1 - y0) / 2.0, zh],
        yaw: 0.0,
        kind,
    }
}

/// Greedy rectangle cover, rows first: take the first free cell in row-major
/// order, extend right over equal free labels, then extend down while the
/// whole run matches. Labels never mix, so every kind/zone is covered
/// separately. Rectangles are [i0, j0, i1, j1] in cell units, end exclusive.
fn cover(width: usize, height: usize, mut labels: Vec<u8>) -> Vec<([isize; 4], u8)> {
    let mut out = Vec::new();
    for j in 0..height {
        for i in 0..width {
            let label = labels[j * width + i];
            if label == 0 {
                continue;
            }
            let mut run = 1;
            while i + run < width && labels[j * width + i + run] == label {
                run += 1;
            }
            let mut rows = 1;
            while j + rows < height
                && labels[(j + rows) * width + i..][..run]
                    .iter()
                    .all(|&l| l == label)
            {
                rows += 1;
            }
            for row in j..j + rows {
                labels[row * width + i..][..run].fill(0);
            }
            out.push((
                [
                    i as isize,
                    j as isize,
                    (i + run) as isize,
                    (j + rows) as isize,
                ],
                label,
            ));
        }
    }
    out
}

/// The region without floor beyond a stair edge, as `contact::unsupported`
/// defines it: right-hand side of the segment, depth `TREAD`, between the
/// segment's end normals.
enum Strip {
    /// Edge parallel to an axis: the strip is one rectangle, cut exactly.
    Exact(Rect),
    /// Slanted edge: the strip is a convex quadrilateral. It is approximated
    /// by columns of `RESOLUTION` along the axis the edge is closest to, so
    /// the boundaries have slope <= 1 in that frame. `swap` means the frame
    /// has x and y exchanged. Each column is [x0, lo, x1, hi] in that frame.
    Slanted { swap: bool, columns: Vec<Rect> },
}

impl Strip {
    /// `floor` is the floor's extent along X and Y from the origin: a slanted
    /// strip is made of columns, and none is made where there is no floor.
    fn new(edge: [f64; 4], floor: [f64; 2]) -> Result<Self, Error> {
        let [ax, ay, bx, by] = edge;
        let (u, v) = (bx - ax, by - ay);
        let length = u.hypot(v);
        if !edge.iter().all(|c| c.is_finite()) || !(length > 1e-9) {
            return Err(Error::damaged("Degenerate stair edge"));
        }
        if v.abs() <= AXIS_TOLERANCE {
            // Along X: down = -(y - ay) * u, so the strip lies below the edge
            // when u > 0 and above it when u < 0.
            let (x0, x1) = (ax.min(bx), ax.max(bx));
            return Ok(Self::Exact(if u > 0.0 {
                [x0, ay - TREAD, x1, ay]
            } else {
                [x0, ay, x1, ay + TREAD]
            }));
        }
        if u.abs() <= AXIS_TOLERANCE {
            // Along Y: down = (x - ax) * v.
            let (y0, y1) = (ay.min(by), ay.max(by));
            return Ok(Self::Exact(if v > 0.0 {
                [ax, y0, ax + TREAD, y1]
            } else {
                [ax - TREAD, y0, ax, y1]
            }));
        }
        let (nx, ny) = (v / length * TREAD, -u / length * TREAD);
        let mut quad = [[ax, ay], [bx, by], [bx + nx, by + ny], [ax + nx, ay + ny]];
        let swap = v.abs() > u.abs();
        if swap {
            quad = quad.map(|[x, y]| [y, x]);
        }
        let x_min = quad.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
        let x_max = quad.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
        // Columns lie on a fixed grid anchored at the strip's own extent, so
        // floor and pit are cut at the same places.
        let count = ((x_max - x_min) / RESOLUTION).ceil().max(1.0) as usize;
        let extent = floor[usize::from(swap)];
        let first = (-x_min / RESOLUTION).floor().max(0.0) as usize;
        let past = ((extent - x_min) / RESOLUTION).ceil().max(0.0) as usize;
        let mut columns = Vec::new();
        for k in first..past.min(count) {
            let x0 = x_min + k as f64 * RESOLUTION;
            let x1 = (x0 + RESOLUTION).min(x_max);
            if let Some((lo, hi)) = section(&quad, (x0 + x1) / 2.0) {
                columns.push([x0, lo, x1, hi]);
            }
        }
        Ok(Self::Slanted { swap, columns })
    }

    /// Rectangles that together are the strip, in map coordinates.
    fn region(&self) -> Vec<Rect> {
        match self {
            Self::Exact(r) => vec![*r],
            Self::Slanted { swap, columns } => columns.iter().map(|c| unswap(*c, *swap)).collect(),
        }
    }

    /// `rect` minus the strip, as disjoint rectangles.
    fn cut(&self, rect: Rect) -> Vec<Rect> {
        match self {
            Self::Exact(s) => subtract(rect, *s),
            Self::Slanted { swap, columns } => {
                let [x0, y0, x1, y1] = unswap(rect, *swap);
                // Columns are sorted by x; walk the ones that overlap.
                let first = columns.partition_point(|c| c[2] <= x0);
                let mut out = Vec::new();
                let mut cursor = x0;
                for &[cx0, lo, cx1, hi] in &columns[first..] {
                    if cx0 >= x1 {
                        break;
                    }
                    if lo >= y1 || hi <= y0 {
                        continue; // this column misses the rectangle
                    }
                    let (a, b) = (cx0.max(x0), cx1.min(x1));
                    out.push([cursor, y0, a, y1]);
                    out.push([a, y0, b, lo.max(y0)]);
                    out.push([a, hi.min(y1), b, y1]);
                    cursor = b;
                }
                out.push([cursor, y0, x1, y1]);
                out.retain(|r| r[2] - r[0] > 1e-9 && r[3] - r[1] > 1e-9);
                out.into_iter().map(|r| unswap(r, *swap)).collect()
            }
        }
    }
}

/// Exchange x and y of a rectangle (its own inverse).
fn unswap(r: Rect, swap: bool) -> Rect {
    if swap {
        [r[1], r[0], r[3], r[2]]
    } else {
        r
    }
}

/// Range of y where the vertical line at `x` crosses a convex quadrilateral.
fn section(quad: &[[f64; 2]; 4], x: f64) -> Option<(f64, f64)> {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for k in 0..4 {
        let ([px, py], [qx, qy]) = (quad[k], quad[(k + 1) % 4]);
        if (px - x) * (qx - x) > 0.0 {
            continue;
        }
        let ys = if px == qx {
            [py, qy]
        } else {
            let y = py + (qy - py) * (x - px) / (qx - px);
            [y, y]
        };
        for y in ys {
            lo = lo.min(y);
            hi = hi.max(y);
        }
    }
    (lo <= hi).then_some((lo, hi))
}

/// `a` minus `b` as up to four disjoint rectangles.
fn subtract(a: Rect, b: Rect) -> Vec<Rect> {
    let [ax0, ay0, ax1, ay1] = a;
    let [bx0, by0, bx1, by1] = b;
    if bx0 >= ax1 || bx1 <= ax0 || by0 >= ay1 || by1 <= ay0 {
        return vec![a];
    }
    let (mx0, mx1) = (bx0.max(ax0), bx1.min(ax1));
    let mut out = vec![
        [ax0, ay0, mx0, ay1],
        [mx1, ay0, ax1, ay1],
        [mx0, ay0, mx1, by0.max(ay0)],
        [mx0, by1.min(ay1), mx1, ay1],
    ];
    out.retain(|r| r[2] > r[0] && r[3] > r[1]);
    out
}

// Point queries: the tests check the boxes with them; the engine hands the
// boxes to the dynamics and asks it instead.
#[cfg(test)]
impl Slab {
    /// Whether a map point lies inside the footprint (half-open, so two
    /// touching slabs never both claim a point).
    fn covers(&self, x: f64, y: f64) -> bool {
        let (dx, dy) = (x - self.center[0], y - self.center[1]);
        let (lx, ly) = if self.yaw == 0.0 {
            (dx, dy)
        } else {
            let (s, c) = self.yaw.sin_cos();
            (c * dx + s * dy, -s * dx + c * dy)
        };
        lx >= -self.half[0] && lx < self.half[0] && ly >= -self.half[1] && ly < self.half[1]
    }

    fn top(&self) -> f64 {
        self.center[2] + self.half[2]
    }
}

impl Scene {
    /// Move the scene from map coordinates into the robot's world frame: the
    /// inverse of `lidar::map_pose` for the given `start` [x, y, yaw]. That
    /// function maps a world pose to the map as p_map = start + R(yaw) p_world,
    /// so each box is shifted by -start and rotated by -yaw about the origin.
    pub fn to_world(&self, start: [f64; 3]) -> Scene {
        let [sx, sy, yaw] = start;
        let (s, c) = yaw.sin_cos();
        let slabs = self
            .slabs
            .iter()
            .map(|b| {
                let (dx, dy) = (b.center[0] - sx, b.center[1] - sy);
                Slab {
                    center: [c * dx + s * dy, -s * dx + c * dy, b.center[2]],
                    yaw: wrap(b.yaw - yaw),
                    ..*b
                }
            })
            .collect();
        Scene { slabs }
    }

    /// Top height and kind of the highest slab under a map point.
    #[cfg(test)]
    pub fn surface_at(&self, x: f64, y: f64) -> Option<(f64, Kind)> {
        self.slabs
            .iter()
            .filter(|b| b.covers(x, y))
            .map(|b| (b.top(), b.kind))
            .max_by(|a, b| a.0.total_cmp(&b.0))
    }

    /// True inside a wall or unknown footprint: space the robot cannot enter.
    #[cfg(test)]
    pub fn blocked(&self, x: f64, y: f64) -> bool {
        self.slabs
            .iter()
            .any(|b| matches!(b.kind, Kind::Wall | Kind::Unknown) && b.covers(x, y))
    }
}

/// Wrap an angle into (-pi, pi].
fn wrap(a: f64) -> f64 {
    let r = a.rem_euclid(TAU);
    if r > TAU / 2.0 {
        r - TAU
    } else {
        r
    }
}

#[cfg(test)]
mod tests;
