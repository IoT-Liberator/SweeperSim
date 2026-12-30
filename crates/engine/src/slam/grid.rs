// SPDX-License-Identifier: Apache-2.0
//! The occupancy grid the rays are drawn into, and the likelihood field made
//! from its walls.

use super::{Pose, Ray};

pub const SIZE: usize = 1024;
pub const CELL: f64 = 0.05;
const CENTER: f64 = (SIZE / 2) as f64;

pub struct GridView<'a> {
    /// Bottom-up classes in the RobotMap encoding: unknown 0, wall 1, free 255.
    pub classes: &'a [u8],
    pub revision: u64,
    pub boundary_hits: u64,
}

pub(super) struct Grid {
    odds: Vec<i8>,
    classes: Vec<u8>,
    marks: Vec<u8>,
    touched: Vec<usize>,
    revision: u64,
    boundary_hits: u64,
}

impl Default for Grid {
    fn default() -> Self {
        Self {
            odds: vec![0; SIZE * SIZE],
            classes: vec![0; SIZE * SIZE],
            marks: vec![0; SIZE * SIZE],
            touched: Vec::new(),
            revision: 0,
            boundary_hits: 0,
        }
    }
}

fn index(x: i32, y: i32) -> Option<usize> {
    (x >= 0 && x < SIZE as i32 && y >= 0 && y < SIZE as i32).then(|| y as usize * SIZE + x as usize)
}

fn grid_point([x, y]: [f64; 2]) -> [f64; 2] {
    [x / CELL + CENTER, y / CELL + CENTER]
}

impl Grid {
    pub fn view(&self) -> GridView<'_> {
        GridView {
            classes: &self.classes,
            revision: self.revision,
            boundary_hits: self.boundary_hits,
        }
    }

    fn mark(&mut self, i: usize, class: u8) {
        if self.marks[i] == 0 {
            self.touched.push(i);
        }
        self.marks[i] = self.marks[i].max(class);
    }

    pub fn insert(&mut self, pose: Pose, rays: &[Ray]) {
        for ray in rays {
            let from = grid_point(pose.point(ray.origin));
            let to = grid_point(pose.point(ray.hit));
            self.trace(from, to);
        }
        let mut changed = false;
        for i in self.touched.drain(..) {
            let delta = if self.marks[i] == 2 { 4 } else { -1 };
            self.marks[i] = 0;
            self.odds[i] = (self.odds[i] + delta).clamp(-12, 12);
            let class = match self.odds[i] {
                4.. => 1,
                ..=-2 => 255,
                _ => 0,
            };
            changed |= self.classes[i] != class;
            self.classes[i] = class;
        }
        self.revision += u64::from(changed);
    }

    fn trace(&mut self, from: [f64; 2], to: [f64; 2]) {
        let cell = |p: [f64; 2]| index(p[0].floor() as i32, p[1].floor() as i32);
        let hit = cell(to);
        self.boundary_hits += u64::from(hit.is_none() || cell(from).is_none());
        let delta = [to[0] - from[0], to[1] - from[1]];
        let (mut enter, mut exit) = (0.0_f64, 1.0_f64);
        // Parametric slab clipping avoids traversing cells outside the map.
        for axis in 0..2 {
            if delta[axis] == 0.0 {
                if !(0.0..SIZE as f64).contains(&from[axis]) {
                    return;
                }
            } else {
                let t0 = -from[axis] / delta[axis];
                let t1 = (SIZE as f64 - from[axis]) / delta[axis];
                enter = enter.max(t0.min(t1));
                exit = exit.min(t0.max(t1));
            }
        }
        if enter > exit {
            return;
        }
        let start = std::array::from_fn::<_, 2, _>(|i| from[i] + enter * delta[i]);
        let mut at = start.map(|v| (v.floor() as i32).clamp(0, SIZE as i32 - 1));
        let step = delta.map(|v| if v < 0.0 { -1 } else { 1 });
        let stride = delta.map(|v| 1.0 / v.abs());
        let mut next = std::array::from_fn::<_, 2, _>(|i| {
            if delta[i] == 0.0 {
                f64::INFINITY
            } else {
                (f64::from(at[i] + i32::from(step[i] > 0)) - from[i]) / delta[i]
            }
        });
        while let Some(i) = index(at[0], at[1]) {
            if Some(i) == hit {
                break;
            }
            let leave = next[0].min(next[1]).min(exit);
            if leave > enter {
                self.mark(i, 1);
            }
            if leave >= exit {
                break;
            }
            enter = leave;
            for axis in 0..2 {
                if next[axis] == enter {
                    at[axis] += step[axis];
                    next[axis] += stride[axis];
                }
            }
        }
        if let Some(i) = hit {
            self.mark(i, 2);
        }
    }
}

pub(super) struct Field {
    pub values: Vec<u8>,
    pub side: usize,
    /// Grid coordinates of the lower left cell centre, in cell units.
    pub origin: [i32; 2],
    revision: Option<u64>,
    stamp: Vec<(i32, i32, u8)>,
}

impl Field {
    pub fn new() -> Self {
        let mut stamp = Vec::new();
        for y in -4i32..=4 {
            for x in -4i32..=4 {
                let d2 = x * x + y * y;
                if d2 <= 16 {
                    let weight = (255.0
                        * (-f64::from(d2) * CELL * CELL / (2.0 * 0.075 * 0.075)).exp())
                    .round_ties_even() as u8;
                    stamp.push((x, y, weight));
                }
            }
        }
        Self {
            values: Vec::new(),
            side: 0,
            origin: [0; 2],
            revision: None,
            stamp,
        }
    }

    pub fn prepare(&mut self, grid: &Grid, pose: Pose, reach_m: f64) {
        // Preserve room for cache and stamp margins even for poses way
        // outside the map. Their field samples still have zero likelihood.
        let bound = f64::from(i32::MAX / 2);
        let [x, y] = grid_point([pose.x, pose.y]).map(|v| v.floor().clamp(-bound, bound) as i32);
        let reach = (reach_m / CELL).ceil() as i32 + 2;
        let side = self.side as i32;
        let [ox, oy] = self.origin;
        let fits =
            x - reach >= ox && y - reach >= oy && x + reach < ox + side && y + reach < oy + side;
        if fits && self.revision == Some(grid.revision) {
            return;
        }
        if !fits {
            let half = 140.max(reach + 5);
            self.side = (2 * half) as usize;
            self.origin = [x - half, y - half];
        }
        self.revision = Some(grid.revision);
        self.values.resize(self.side * self.side, 0);
        self.values.fill(0);
        let side = self.side as i32;
        let [ox, oy] = self.origin;
        for y in (oy - 4).max(0)..(oy + side + 4).min(SIZE as i32) {
            for x in (ox - 4).max(0)..(ox + side + 4).min(SIZE as i32) {
                if grid.classes[y as usize * SIZE + x as usize] != 1 {
                    continue;
                }
                for &(dx, dy, v) in &self.stamp {
                    let (i, j) = (x + dx - ox, y + dy - oy);
                    if (0..side).contains(&i) && (0..side).contains(&j) {
                        let at = j as usize * self.side + i as usize;
                        self.values[at] = self.values[at].max(v);
                    }
                }
            }
        }
    }

    pub fn point(&self, x: f64, y: f64) -> [f64; 2] {
        [
            x / CELL + CENTER - 0.5 - f64::from(self.origin[0]),
            y / CELL + CENTER - 0.5 - f64::from(self.origin[1]),
        ]
    }

    pub fn sample(&self, x: f64, y: f64) -> u32 {
        const Q: u32 = 256;
        let xq = (x * Q as f64).round_ties_even() as i32;
        let yq = (y * Q as f64).round_ties_even() as i32;
        let i = xq >> 8;
        let j = yq >> 8;
        if i < 0 || j < 0 || i as usize + 1 >= self.side || j as usize + 1 >= self.side {
            return 0;
        }
        let fx = xq as u32 & (Q - 1);
        let fy = yq as u32 & (Q - 1);
        let at = j as usize * self.side + i as usize;
        let top = self.values[at] as u32 * (Q - fx) + self.values[at + 1] as u32 * fx;
        let next = at + self.side;
        let bottom = self.values[next] as u32 * (Q - fx) + self.values[next + 1] as u32 * fx;
        (top * (Q - fy) + bottom * fy + Q * Q / 2) / (Q * Q)
    }
}
