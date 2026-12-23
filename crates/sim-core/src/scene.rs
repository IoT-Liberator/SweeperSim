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

use std::f64::consts::TAU;

/// Uniform field in scene axes (+Z up), in microtesla. Keep full precision
/// through the scene command, the run banner and the recording header.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagneticField(pub(crate) [f64; 3]);

impl std::str::FromStr for MagneticField {
    type Err = String;

    fn from_str(text: &str) -> Result<Self, String> {
        let bad = "magneticFieldUt expects three finite components X,Y,Z in microtesla";
        let mut parts = text.split(',');
        let mut xyz = [0.0; 3];
        for component in &mut xyz {
            *component = parts.next().and_then(|v| v.trim().parse::<f64>().ok())
                .filter(|v| v.is_finite()).ok_or(bad)?;
        }
        if parts.next().is_some() {
            return Err(bad.into());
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
/// private `TREAD` of `contact.rs`; the stair tests compare both.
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
pub fn open_floor(edge: [f64; 4], options: Options) -> Result<Vec<Slab>, String> {
    let [ax, ay, bx, by] = edge;
    let length = (bx - ax).hypot(by - ay);
    if !edge.iter().all(|c| c.is_finite()) || !(length > 1e-9) {
        return Err("Degenerate stair edge".into());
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
) -> Result<Scene, String> {
    if width == 0 || height == 0 || width.checked_mul(height) != Some(grid.len()) {
        return Err("Scene grid dimensions do not match its cell count".into());
    }
    if !grid
        .iter()
        .all(|c| matches!(c, b'#' | b'?' | b'.' | b'A'..=b'J'))
    {
        return Err("Unknown scene grid symbol".into());
    }
    if cell <= 0.0 || !cell.is_finite() {
        return Err("Invalid scene resolution".into());
    }
    let positive = |v: f64| v > 0.0 && v.is_finite();
    if !(positive(options.wall_height)
        && positive(options.pit_depth)
        && positive(options.floor_thickness))
    {
        return Err("Invalid scene options".into());
    }
    let strip = match edge {
        Some(e) => Some(Strip::new(e)?),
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
    fn new(edge: [f64; 4]) -> Result<Self, String> {
        let [ax, ay, bx, by] = edge;
        let (u, v) = (bx - ax, by - ay);
        let length = u.hypot(v);
        if !edge.iter().all(|c| c.is_finite()) || !(length > 1e-9) {
            return Err("Degenerate stair edge".into());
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
        let mut columns = Vec::with_capacity(count);
        for k in 0..count {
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
#[cfg_attr(not(test), allow(dead_code))]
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
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn surface_at(&self, x: f64, y: f64) -> Option<(f64, Kind)> {
        self.slabs
            .iter()
            .filter(|b| b.covers(x, y))
            .map(|b| (b.top(), b.kind))
            .max_by(|a, b| a.0.total_cmp(&b.0))
    }

    /// True inside a wall or unknown footprint: space the robot cannot enter.
    #[cfg_attr(not(test), allow(dead_code))]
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
mod tests {
    use super::*;
    use crate::contact::unsupported;
    use std::time::Instant;

    /// Tiny xorshift64* generator so tests are deterministic without crates.
    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            self.0.wrapping_mul(0x2545F4914F6CDD1D)
        }
        fn below(&mut self, n: u64) -> u64 {
            self.next() % n
        }
        fn unit(&mut self) -> f64 {
            (self.next() >> 11) as f64 / (1u64 << 53) as f64
        }
    }

    fn mm(v: f64) -> i64 {
        (v * 1e6).round() as i64
    }

    /// Order-independent key of a slab (micrometres).
    fn key(b: &Slab) -> (String, [i64; 6]) {
        let c = b.center.map(mm);
        let h = b.half.map(mm);
        (
            format!("{:?}", b.kind),
            [c[0], c[1], c[2], h[0], h[1], h[2]],
        )
    }

    fn sorted(slabs: &[Slab]) -> Vec<(String, [i64; 6])> {
        let mut v: Vec<_> = slabs.iter().map(key).collect();
        v.sort();
        v
    }

    fn expect(rect: [isize; 4], cell: f64, o: Options, kind: Kind) -> Slab {
        let r = rect.map(|v| v as f64 * cell);
        let z = match kind {
            Kind::Floor { .. } => (-o.floor_thickness / 2.0, o.floor_thickness / 2.0),
            _ => (o.wall_height / 2.0, o.wall_height / 2.0),
        };
        slab(r, z, kind)
    }

    /// Expected kind and top of a cell, straight from the grid symbol.
    fn truth(symbol: u8, o: Options) -> (f64, Kind) {
        match symbol {
            b'#' => (o.wall_height, Kind::Wall),
            b'?' => (o.wall_height, Kind::Unknown),
            b'.' => (0.0, Kind::Floor { zone: 0 }),
            z => (0.0, Kind::Floor { zone: z - b'A' + 1 }),
        }
    }

    #[test]
    fn hand_written_grid_has_the_expected_slabs() {
        let grid = b"######\
                     #..AA?\
                     #..A.#\
                     ##?###";
        let (cell, o) = (0.5, Options::default());
        let scene = build(6, 4, cell, grid, None, o).unwrap();
        let mut want = Vec::new();
        for r in [
            [0, 0, 6, 1],
            [0, 1, 1, 4],
            [5, 2, 6, 4],
            [1, 3, 2, 4],
            [3, 3, 5, 4],
        ] {
            want.push(expect(r, cell, o, Kind::Wall));
        }
        for r in [[5, 1, 6, 2], [2, 3, 3, 4]] {
            want.push(expect(r, cell, o, Kind::Unknown));
        }
        // The frame around the grid.
        for r in [[-1, -1, 7, 0], [-1, 4, 7, 5], [-1, 0, 0, 4], [6, 0, 7, 4]] {
            want.push(expect(r, cell, o, Kind::Unknown));
        }
        for r in [[1, 1, 3, 3], [4, 2, 5, 3]] {
            want.push(expect(r, cell, o, Kind::Floor { zone: 0 }));
        }
        for r in [[3, 1, 5, 2], [3, 2, 4, 3]] {
            want.push(expect(r, cell, o, Kind::Floor { zone: 1 }));
        }
        assert_eq!(sorted(&scene.slabs), sorted(&want));

        let probe = |x: f64, y: f64, symbol: u8| {
            let (top, kind) = truth(symbol, o);
            assert_eq!(scene.surface_at(x, y), Some((top, kind)), "at {x},{y}");
            assert_eq!(scene.blocked(x, y), symbol == b'#' || symbol == b'?');
        };
        for j in 0..4 {
            for i in 0..6 {
                let s = grid[j * 6 + i];
                let (x0, y0) = (i as f64 * cell, j as f64 * cell);
                probe(x0 + cell / 2.0, y0 + cell / 2.0, s);
                for (dx, dy) in [
                    (0.001, 0.001),
                    (cell - 0.001, 0.001),
                    (0.001, cell - 0.001),
                    (cell - 0.001, cell - 0.001),
                ] {
                    probe(x0 + dx, y0 + dy, s);
                }
            }
        }
        // The frame blocks, farther out nothing exists.
        assert!(scene.blocked(-0.25, 1.0) && scene.blocked(3.25, 2.25));
        assert!(!scene.blocked(-0.75, 1.0) && scene.surface_at(-0.75, 1.0).is_none());
    }

    fn random_grid(rng: &mut Rng) -> (usize, usize, Vec<u8>) {
        let (w, h) = (1 + rng.below(40) as usize, 1 + rng.below(30) as usize);
        let symbols = b"##??....ABCDEFGHIJ";
        let grid = (0..w * h)
            .map(|_| symbols[rng.below(symbols.len() as u64) as usize])
            .collect();
        (w, h, grid)
    }

    /// Interiors of two axis-aligned slabs overlap in plan and in height.
    fn overlap(a: &Slab, b: &Slab) -> bool {
        (0..3).all(|k| (a.center[k] - b.center[k]).abs() < a.half[k] + b.half[k] - 1e-12)
    }

    fn area(b: &Slab) -> f64 {
        4.0 * b.half[0] * b.half[1]
    }

    #[test]
    fn random_grids_agree_with_the_cells() {
        let mut rng = Rng(0x9E3779B97F4A7C15);
        let o = Options::default();
        for _ in 0..200 {
            let (w, h, grid) = random_grid(&mut rng);
            let cell = 0.05;
            let scene = build(w, h, cell, &grid, None, o).unwrap();
            for j in 0..h {
                for i in 0..w {
                    let s = grid[j * w + i];
                    let (x, y) = ((i as f64 + 0.5) * cell, (j as f64 + 0.5) * cell);
                    assert_eq!(scene.surface_at(x, y), Some(truth(s, o)));
                    assert_eq!(scene.blocked(x, y), matches!(s, b'#' | b'?'));
                }
            }
            for (n, a) in scene.slabs.iter().enumerate() {
                for b in &scene.slabs[n + 1..] {
                    let same = std::mem::discriminant(&a.kind) == std::mem::discriminant(&b.kind);
                    assert!(!(same && overlap(a, b)), "{a:?} overlaps {b:?}");
                }
            }
            let count = |f: &dyn Fn(u8) -> bool| grid.iter().filter(|&&c| f(c)).count() as f64;
            let total = |f: &dyn Fn(&Kind) -> bool| {
                scene
                    .slabs
                    .iter()
                    .filter(|b| f(&b.kind))
                    .map(area)
                    .sum::<f64>()
            };
            let a = cell * cell;
            let frame = 2.0 * (w + 2) as f64 * a + 2.0 * h as f64 * a;
            let eq = |x: f64, y: f64| assert!((x - y).abs() < 1e-9, "{x} vs {y}");
            eq(total(&|k| *k == Kind::Wall), count(&|c| c == b'#') * a);
            eq(
                total(&|k| *k == Kind::Unknown),
                count(&|c| c == b'?') * a + frame,
            );
            for zone in 0..=10u8 {
                let symbol = if zone == 0 { b'.' } else { b'A' + zone - 1 };
                eq(
                    total(&|k| *k == Kind::Floor { zone }),
                    count(&|c| c == symbol) * a,
                );
            }
        }
    }

    /// Deterministic stand-in for the real 297 x 255 map: 4 x 3 rooms with
    /// 2-cell walls and doors, unknown pockets and random furniture until the
    /// wall cell count reaches that of the real map (11,655).
    fn synthetic_map() -> (usize, usize, Vec<u8>) {
        let (w, h) = (297usize, 255usize);
        let mut g = vec![b'.'; w * h];
        for j in 0..h {
            for i in 0..w {
                let (rx, ry) = ((i * 4 / w).min(3), (j * 3 / h).min(2));
                if (rx + ry) % 3 != 0 {
                    g[j * w + i] = b'A' + ((rx + ry * 4) % 10) as u8;
                }
            }
        }
        let (xs, ys) = ([74, 148, 222], [85, 170]);
        for j in 0..h {
            for i in 0..w {
                let border = i < 2 || j < 2 || i >= w - 2 || j >= h - 2;
                // Door: 16 cells in the middle of each room's wall segment.
                let band_y = (j % 85) as isize - 42;
                let band_x = (i % 74) as isize - 37;
                let vertical = xs.iter().any(|&x| i >= x && i < x + 2) && band_y.abs() > 8;
                let horizontal = ys.iter().any(|&y| j >= y && j < y + 2) && band_x.abs() > 8;
                if border || vertical || horizontal {
                    g[j * w + i] = b'#';
                }
            }
        }
        for j in 5..15 {
            for i in 5..15 {
                g[j * w + i] = b'?';
            }
        }
        let mut rng = Rng(42);
        let mut walls = g.iter().filter(|&&c| c == b'#').count();
        while walls < 11_655 {
            let (fw, fh) = (2 + rng.below(8) as usize, 2 + rng.below(8) as usize);
            let (x0, y0) = (
                rng.below((w - fw) as u64) as usize,
                rng.below((h - fh) as u64) as usize,
            );
            for j in y0..y0 + fh {
                for i in x0..x0 + fw {
                    if !matches!(g[j * w + i], b'#' | b'?') && walls < 11_655 {
                        g[j * w + i] = b'#';
                        walls += 1;
                    }
                }
            }
        }
        (w, h, g)
    }

    #[test]
    fn large_map_stays_small_and_fast() {
        let (w, h, g) = synthetic_map();
        let walls = g.iter().filter(|&&c| c == b'#').count();
        assert_eq!(walls, 11_655);
        let started = Instant::now();
        let scene = build(w, h, 0.05, &g, None, Options::default()).unwrap();
        let elapsed = started.elapsed();
        let n = |f: fn(&Kind) -> bool| scene.slabs.iter().filter(|b| f(&b.kind)).count();
        let (nw, nu, nf) = (
            n(|k| *k == Kind::Wall),
            n(|k| *k == Kind::Unknown),
            n(|k| matches!(k, Kind::Floor { .. })),
        );
        eprintln!(
            "scene {w}x{h}: {walls} wall cells -> {nw} wall, {nu} unknown, {nf} floor \
             = {} slabs in {elapsed:?}",
            scene.slabs.len()
        );
        // Upper bounds: the rooms contribute a few dozen long wall strips and
        // each furniture block at most a handful of rectangles, so a greedy
        // cover stays within the low hundreds. 600 leaves headroom for a
        // different furniture draw while still catching a per-cell cover.
        assert!(nw <= 600, "{nw} wall slabs");
        assert!(scene.slabs.len() <= 1500, "{} slabs", scene.slabs.len());
        if !cfg!(debug_assertions) {
            assert!(elapsed.as_millis() < 50, "build took {elapsed:?}");
        }
    }

    /// 3 m x 2 m floor of two zones, bounded by walls, for the stair tests.
    fn floor_room() -> (usize, usize, f64, Vec<u8>) {
        let (w, h) = (60usize, 40usize);
        let mut g = vec![b'.'; w * h];
        for j in 0..h {
            for i in 0..w {
                if i == 0 || j == 0 || i == w - 1 || j == h - 1 {
                    g[j * w + i] = b'#';
                } else if i >= 30 {
                    g[j * w + i] = b'A';
                }
            }
        }
        (w, h, 0.05, g)
    }

    /// Compare `unsupported` with the scene at many random points near the
    /// edge. `slack` is how close to a strip boundary a mismatch may be.
    fn check_edge(edge: [f64; 4], slack: Option<f64>) -> Scene {
        let (w, h, cell, g) = floor_room();
        let o = Options::default();
        let scene = build(w, h, cell, &g, Some(edge), o).unwrap();
        let mut rng = Rng(7);
        let [ax, ay, bx, by] = edge;
        let (cx, cy) = ((ax + bx) / 2.0, (ay + by) / 2.0);
        let reach = (bx - ax).hypot(by - ay) / 2.0 + TREAD + 0.05;
        let (len, (u, v)) = ((bx - ax).hypot(by - ay), (bx - ax, by - ay));
        let mut inside = 0;
        for _ in 0..1000 {
            let x = (cx + (rng.unit() * 2.0 - 1.0) * reach).clamp(0.06, 2.94);
            let y = (cy + (rng.unit() * 2.0 - 1.0) * reach).clamp(0.06, 1.94);
            let want = unsupported(edge, x, y);
            inside += want as usize;
            let got =
                matches!(scene.surface_at(x, y), Some((top, Kind::Pit)) if top == -o.pit_depth);
            if want != got {
                let slack = slack.unwrap_or_else(|| panic!("mismatch at {x},{y}"));
                let s = ((x - ax) * u + (y - ay) * v) / len;
                let d = ((x - ax) * v - (y - ay) * u) / len;
                let near = [s, s - len, d, d - TREAD].iter().any(|t| t.abs() <= slack);
                assert!(near, "mismatch far from the boundary at {x},{y}");
            }
            // Floor exactly where there is no strip.
            if !want {
                let (top, kind) = scene.surface_at(x, y).unwrap();
                assert!(
                    top == 0.0 && matches!(kind, Kind::Floor { .. }) || got,
                    "{kind:?}"
                );
            }
        }
        assert!(inside > 50, "only {inside} points inside the strip");
        scene
    }

    fn floor_area(scene: &Scene) -> f64 {
        scene
            .slabs
            .iter()
            .filter(|b| matches!(b.kind, Kind::Floor { .. }))
            .map(area)
            .sum()
    }

    #[test]
    fn axis_aligned_stair_edge_is_cut_exactly() {
        let before = {
            let (w, h, cell, g) = floor_room();
            floor_area(&build(w, h, cell, &g, None, Options::default()).unwrap())
        };
        for edge in [
            [1.0, 1.0, 2.5, 1.0],
            [2.5, 1.0, 1.0, 1.0],
            [1.5, 0.4, 1.5, 1.6],
            [1.5, 1.6, 1.5, 0.4],
        ] {
            let scene = check_edge(edge, None);
            let len = (edge[2] - edge[0]).hypot(edge[3] - edge[1]);
            assert!((before - floor_area(&scene) - len * TREAD).abs() < 1e-9);
            let pits: Vec<_> = scene.slabs.iter().filter(|b| b.kind == Kind::Pit).collect();
            assert_eq!(pits.len(), 1);
            assert!((area(pits[0]) - len * TREAD).abs() < 1e-9);
            let top = pits[0].center[2] + pits[0].half[2];
            assert!((top + 0.18).abs() < 1e-12);
        }
    }

    #[test]
    fn rotated_stair_edge_is_cut_within_a_few_millimetres() {
        let a = 20f64.to_radians();
        for (flip, a0) in [(1.0, [1.0, 0.6]), (-1.0, [2.4, 1.4])] {
            let len = 1.2;
            let edge = [
                a0[0],
                a0[1],
                a0[0] + flip * len * a.cos(),
                a0[1] + flip * len * a.sin(),
            ];
            let (w, h, cell, g) = floor_room();
            let before = floor_area(&build(w, h, cell, &g, None, Options::default()).unwrap());
            let scene = check_edge(edge, Some(0.006));
            // Overall area removed matches the strip (sampling error is tiny).
            assert!((before - floor_area(&scene) - len * TREAD).abs() < 2e-3);
        }
        // Mostly vertical, slanted edge exercises the swapped frame.
        let b = 70f64.to_radians();
        check_edge(
            [1.2, 0.5, 1.2 + 1.0 * b.cos(), 0.5 + 1.0 * b.sin()],
            Some(0.006),
        );
    }

    #[test]
    fn open_floor_has_the_pit_exactly_where_the_edge_leaves_no_floor() {
        let o = Options::default();
        let mut rng = Rng(11);
        for edge in [
            [1.0, 1.0, 2.5, 1.0],
            [1.5, 1.6, 1.5, 0.4],
            [1.0, 0.6, 1.0 + 1.2 * 0.94, 0.6 + 1.2 * 0.342],
            [2.4, 1.4, 2.4 - 0.5, 1.4 - 0.9],
        ] {
            let scene = Scene { slabs: open_floor(edge, o).unwrap() };
            assert_eq!(scene.slabs.len(), 5);
            let mut inside = 0;
            for _ in 0..2000 {
                let (x, y) = (rng.unit() * 3.0, rng.unit() * 2.0);
                let pit = unsupported(edge, x, y);
                inside += pit as usize;
                let want = if pit { (-o.pit_depth, Kind::Pit) } else { (0.0, Kind::Floor { zone: 0 }) };
                let (top, kind) = scene.surface_at(x, y).unwrap();
                assert_eq!(kind, want.1, "at {x},{y}");
                assert!((top - want.0).abs() < 1e-12);
                assert!(!scene.blocked(x, y));
            }
            assert!(inside > 20, "{inside}");
            // Far from the edge there is still floor.
            assert!(matches!(scene.surface_at(-200.0, 300.0), Some((_, Kind::Floor { .. }))));
        }
        assert!(open_floor([1.0, 1.0, 1.0, 1.0], o).is_err());
    }

    #[test]
    fn to_world_inverts_the_map_pose() {
        // Same formula as `lidar::map_pose` (private there): world pose
        // [u, v, angle] seen from a start [x, y, yaw] lands at this map pose.
        let map_pose = |[x, y, yaw]: [f64; 3], [u, v, a]: [f64; 3]| {
            let (s, c) = yaw.sin_cos();
            [x + c * u - s * v, y + s * u + c * v, yaw + a]
        };
        let (w, h, cell, g) = floor_room();
        let map = build(
            w,
            h,
            cell,
            &g,
            Some([1.0, 1.0, 2.0, 1.0]),
            Options::default(),
        )
        .unwrap();
        for start in [[1.3, -0.7, 0.9], [0.0, 0.0, 0.0], [2.0, 1.5, -2.5]] {
            let world = map.to_world(start);
            assert_eq!(world.slabs.len(), map.slabs.len());
            for (m, wd) in map.slabs.iter().zip(&world.slabs) {
                assert_eq!(m.kind, wd.kind);
                let p = map_pose(start, [wd.center[0], wd.center[1], wd.yaw]);
                assert!((p[0] - m.center[0]).abs() < 1e-12 && (p[1] - m.center[1]).abs() < 1e-12);
                assert!((wrap(p[2] - m.yaw)).abs() < 1e-12);
                // A corner of the box lands on the map box's corner.
                let (s, c) = wd.yaw.sin_cos();
                let (hx, hy) = (wd.half[0], wd.half[1]);
                let corner = [
                    wd.center[0] + c * hx - s * hy,
                    wd.center[1] + s * hx + c * hy,
                    0.0,
                ];
                let q = map_pose(start, corner);
                assert!((q[0] - (m.center[0] + hx)).abs() < 1e-12);
                assert!((q[1] - (m.center[1] + hy)).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn invalid_input_is_rejected() {
        let o = Options::default();
        let ok = b"..".as_slice();
        assert!(build(2, 2, 0.05, ok, None, o).is_err());
        assert!(build(0, 2, 0.05, b"", None, o).is_err());
        assert!(build(2, 1, 0.05, b".x", None, o).is_err());
        assert!(build(2, 1, 0.0, ok, None, o).is_err());
        assert!(build(2, 1, f64::NAN, ok, None, o).is_err());
        assert!(build(2, 1, 0.05, ok, Some([1.0, 1.0, 1.0, 1.0]), o).is_err());
        assert!(build(2, 1, 0.05, ok, Some([0.0, 0.0, f64::INFINITY, 1.0]), o).is_err());
        assert!(build(
            2,
            1,
            0.05,
            ok,
            None,
            Options {
                wall_height: 0.0,
                ..o
            }
        )
        .is_err());
        assert!(build(2, 1, 0.05, ok, None, o).is_ok());
    }
}
