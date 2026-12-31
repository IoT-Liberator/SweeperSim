// SPDX-License-Identifier: Apache-2.0
//! How far wall points are from the true walls, and the rigid offset that fits
//! them best. Plain geometry over the floor plan.

use super::FloorPlan;

/// Points farther than this from any wall do not pull the fit.
const REACH: f64 = 0.25;
/// Residual beyond which a point pulls only linearly, m.
const HUBER: f64 = 0.05;
/// Fewest points a fit is made from.
pub const LEAST: usize = 20;

/// The wall faces a sensor can see: cell edges between wall and open floor.
pub struct Walls {
    segments: Vec<[f64; 4]>,
    /// Segments within [`REACH`] of each bucket.
    buckets: Vec<Vec<u32>>,
    columns: usize,
    rows: usize,
}

fn to_segment(p: [f64; 2], [ax, ay, bx, by]: [f64; 4]) -> (f64, [f64; 2]) {
    let (ex, ey) = (bx - ax, by - ay);
    let t = (((p[0] - ax) * ex + (p[1] - ay) * ey) / (ex * ex + ey * ey)).clamp(0.0, 1.0);
    let q = [ax + t * ex, ay + t * ey];
    ((p[0] - q[0]).hypot(p[1] - q[1]), q)
}

impl Walls {
    pub fn new(floor: &FloorPlan) -> Self {
        let (w, h, c) = (floor.width, floor.height, floor.cell);
        let at = |i: usize, j: usize| floor.grid[j * w + i];
        let mut segments = Vec::new();
        for j in 0..h {
            for i in 0..w {
                if at(i, j) != b'#' {
                    continue;
                }
                let (x0, y0, x1, y1) = (
                    i as f64 * c,
                    j as f64 * c,
                    (i + 1) as f64 * c,
                    (j + 1) as f64 * c,
                );
                for (inside, open, segment) in [
                    (i > 0, (i.wrapping_sub(1), j), [x0, y0, x0, y1]),
                    (i + 1 < w, (i + 1, j), [x1, y0, x1, y1]),
                    (j > 0, (i, j.wrapping_sub(1)), [x0, y0, x1, y0]),
                    (j + 1 < h, (i, j + 1), [x0, y1, x1, y1]),
                ] {
                    if inside && FloorPlan::open(at(open.0, open.1)) {
                        segments.push(segment);
                    }
                }
            }
        }
        let (columns, rows) = (
            (w as f64 * c / REACH).ceil() as usize + 1,
            (h as f64 * c / REACH).ceil() as usize + 1,
        );
        let mut buckets = vec![Vec::new(); columns * rows];
        for (index, s) in segments.iter().enumerate() {
            let span = |a: f64, b: f64, n: usize| {
                let low = ((a.min(b) - REACH) / REACH).floor().max(0.0) as usize;
                let high = ((a.max(b) + REACH) / REACH).floor().max(0.0) as usize;
                low..=high.min(n - 1)
            };
            for y in span(s[1], s[3], rows) {
                for x in span(s[0], s[2], columns) {
                    buckets[y * columns + x].push(index as u32);
                }
            }
        }
        Self {
            segments,
            buckets,
            columns,
            rows,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.segments.is_empty()
    }

    /// The nearest wall point within [`REACH`], with its distance.
    fn near(&self, p: [f64; 2]) -> Option<(f64, [f64; 2])> {
        let (x, y) = ((p[0] / REACH).floor(), (p[1] / REACH).floor());
        if x < 0.0 || y < 0.0 || x >= self.columns as f64 || y >= self.rows as f64 {
            return None;
        }
        self.buckets[y as usize * self.columns + x as usize]
            .iter()
            .map(|i| to_segment(p, self.segments[*i as usize]))
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .filter(|n| n.0 <= REACH)
    }

    fn distance(&self, p: [f64; 2]) -> f64 {
        self.near(p).map_or_else(
            || {
                self.segments
                    .iter()
                    .map(|s| to_segment(p, *s).0)
                    .fold(f64::MAX, f64::min)
            },
            |n| n.0,
        )
    }

    /// Root mean square and 95th percentile of the points' wall distances.
    pub fn error(&self, points: &[[f64; 2]]) -> (f64, f64) {
        let mut d: Vec<f64> = points.iter().map(|p| self.distance(*p)).collect();
        d.sort_by(f64::total_cmp);
        let rms = (d.iter().map(|v| v * v).sum::<f64>() / d.len() as f64).sqrt();
        // Nearest rank.
        let rank = (d.len() as f64 * 0.95).ceil() as usize;
        (rms, d[rank.clamp(1, d.len()) - 1])
    }

    /// The offset `[dx, dy, yaw]` (turned about `pivot`, then shifted) that
    /// brings the points closest to the walls: a coarse search within 0.5 m
    /// and 15 degrees, then Gauss-Newton on the distances.
    pub fn align(&self, points: &[[f64; 2]], pivot: [f64; 2]) -> [f64; 3] {
        let few: Vec<[f64; 2]> = points
            .iter()
            .step_by(points.len().div_ceil(300).max(1))
            .copied()
            .collect();
        let cost = |o: [f64; 3]| {
            let (s, c) = o[2].sin_cos();
            few.iter()
                .map(|p| self.near(moved(*p, pivot, o, s, c)).map_or(REACH, |n| n.0))
                .sum::<f64>()
        };
        let mut best = [0.0; 3];
        let mut least = cost(best);
        for turn in -5..=5 {
            for x in -5..=5 {
                for y in -5..=5 {
                    let o = [
                        f64::from(x) * 0.1,
                        f64::from(y) * 0.1,
                        (f64::from(turn) * 3.0f64).to_radians(),
                    ];
                    let found = cost(o);
                    if found < least - 1e-9 {
                        (best, least) = (o, found);
                    }
                }
            }
        }
        for _ in 0..60 {
            let (s, c) = best[2].sin_cos();
            let (mut a, mut b) = ([[0.0; 3]; 3], [0.0; 3]);
            for p in points {
                let q = moved(*p, pivot, best, s, c);
                let Some((d, on)) = self.near(q) else {
                    continue;
                };
                if d < 1e-9 {
                    continue;
                }
                let n = [(q[0] - on[0]) / d, (q[1] - on[1]) / d];
                let arm = [q[0] - pivot[0] - best[0], q[1] - pivot[1] - best[1]];
                let j = [n[0], n[1], n[1] * arm[0] - n[0] * arm[1]];
                let weight = if d > HUBER { HUBER / d } else { 1.0 };
                for r in 0..3 {
                    for k in 0..3 {
                        a[r][k] += weight * j[r] * j[k];
                    }
                    b[r] -= weight * j[r] * d;
                }
            }
            // A direction no wall constrains is left where it is.
            for r in 0..3 {
                a[r][r] += 1e-3 * a[r][r] + 1e-6;
            }
            let Some(step) = solve(a, b) else { break };
            for k in 0..3 {
                best[k] += step[k];
            }
            if step.iter().all(|v| v.abs() < 1e-6) {
                break;
            }
        }
        best
    }
}

fn moved(p: [f64; 2], pivot: [f64; 2], o: [f64; 3], s: f64, c: f64) -> [f64; 2] {
    let (x, y) = (p[0] - pivot[0], p[1] - pivot[1]);
    [
        pivot[0] + c * x - s * y + o[0],
        pivot[1] + s * x + c * y + o[1],
    ]
}

/// The points after an offset.
pub fn apply(points: &[[f64; 2]], pivot: [f64; 2], o: [f64; 3]) -> Vec<[f64; 2]> {
    let (s, c) = o[2].sin_cos();
    points.iter().map(|p| moved(*p, pivot, o, s, c)).collect()
}

fn solve(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for col in 0..3 {
        let pivot = (col..3).max_by(|i, j| a[*i][col].abs().total_cmp(&a[*j][col].abs()))?;
        if a[pivot][col].abs() < 1e-12 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..3 {
            let f = a[row][col] / a[col][col];
            for k in col..3 {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; 3];
    for row in (0..3).rev() {
        x[row] = (b[row] - (row + 1..3).map(|k| a[row][k] * x[k]).sum::<f64>()) / a[row][row];
    }
    Some(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_shifted_and_turned_map_is_found_again() {
        // A 4 x 3 m room of 5 cm cells with a box from (1.0, 1.0) to (1.6, 1.3).
        let (width, height) = (80, 60);
        let grid: Vec<u8> = (0..width * height)
            .map(|k| {
                let (x, y) = (k % width, k / width);
                let wall = x == 0 || y == 0 || x + 1 == width || y + 1 == height;
                let boxed = (20..=32).contains(&x) && (20..=26).contains(&y);
                if wall || boxed {
                    b'#'
                } else {
                    b'.'
                }
            })
            .collect();
        let walls = Walls::new(&FloorPlan {
            width,
            height,
            cell: 0.05,
            grid: &grid,
            no_go: &[],
        });
        // Points on the true faces of the room and the box.
        let mut truth = Vec::new();
        for i in 0..60 {
            let t = f64::from(i) / 59.0;
            truth.extend([
                [0.05 + 3.9 * t, 0.05],
                [0.05, 0.05 + 2.9 * t],
                [3.95, 0.05 + 2.9 * t],
                [0.05 + 3.9 * t, 2.95],
            ]);
            truth.push([1.0 + 0.6 * t, 1.0]);
        }
        let (rms, p95) = walls.error(&truth);
        assert!(rms < 0.01 && p95 < 0.01, "{rms} {p95}");
        let pivot = [2.5, 1.5];
        let off = apply(&truth, pivot, [0.12, -0.08, 0.05]);
        let found = walls.align(&off, pivot);
        let (before, _) = walls.error(&off);
        let (after, p95) = walls.error(&apply(&off, pivot, found));
        assert!(before > 0.05, "{before}");
        assert!(after < 0.01 && p95 < 0.02, "{after} {p95} {found:?}");
        assert!((found[2] + 0.05).abs() < 0.005, "{found:?}");
    }
}
