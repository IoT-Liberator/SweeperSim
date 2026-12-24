// SPDX-License-Identifier: Apache-2.0
//! Fixed-size occupancy grid and the layers navigation keeps on it.
//! All arrays are valid when zeroed.
use crate::geom::*;

pub const N: usize = 480;
pub const CELLS: usize = N * N;
pub const RES: f32 = 0.05;
const ORIGIN: i32 = (N / 2) as i32;

pub const BUMP: u8 = 1;
pub const CLIFF: u8 = 2;
pub const COVERED: u8 = 4;
/// Given up as a cleaning target.
pub const SKIP: u8 = 8;
/// A place the robot got trapped near: do not drive there.
pub const NOGO: u8 = 16;
/// Wall following has passed here.
pub const TRACED: u8 = 32;

/// The clearance that keeps the middle of a cell `reach` metres or more from
/// that of a solid one, with 5 mm to spare where the wall runs along the grid.
pub fn clearance_for(reach: f32) -> u8 {
    let mut units = ceilf((reach + 0.005) / RES * 3.0) as u8;
    // A 3-4 distance reads up to 5 % long off the grid's axes: raise it past
    // every cell that is in truth nearer.
    let cells = (reach / RES) as u8 + 1;
    for a in 0..=cells {
        for b in 0..=a {
            if hypotf(a.into(), b.into()) * RES < reach {
                units = units.max(3 * a + b + 1);
            }
        }
    }
    units
}

pub struct Map {
    /// Clearance below which the body would touch. Clearance is a 3-4 chamfer
    /// distance: 3 units per cell.
    pub clr_body: u8,
    pub lo: [i8; CELLS],
    pub flags: [u8; CELLS],
    pub clr: [u8; CELLS],
    pub room: [u8; CELLS],
    pub min_i: i32,
    pub min_j: i32,
    pub max_i: i32,
    pub max_j: i32,
}

#[inline]
pub fn to_cell(x: f32, y: f32) -> (i32, i32) {
    (floorf(x / RES) as i32 + ORIGIN, floorf(y / RES) as i32 + ORIGIN)
}
#[inline]
pub fn inside(i: i32, j: i32) -> bool {
    i >= 1 && j >= 1 && i < N as i32 - 1 && j < N as i32 - 1
}
#[inline]
pub fn idx(i: i32, j: i32) -> usize {
    j as usize * N + i as usize
}
#[inline]
pub fn centre(c: usize) -> (f32, f32) {
    (((c % N) as i32 - ORIGIN) as f32 * RES + RES / 2.0, ((c / N) as i32 - ORIGIN) as f32 * RES + RES / 2.0)
}
#[inline]
pub fn cell_at(x: f32, y: f32) -> usize {
    let (i, j) = to_cell(x, y);
    idx(i.clamp(1, N as i32 - 2), j.clamp(1, N as i32 - 2))
}

impl Map {
    pub fn clear(&mut self) {
        self.lo.fill(0);
        self.flags.fill(0);
        self.clr.fill(0);
        self.room.fill(0);
        self.min_i = ORIGIN - 1;
        self.min_j = ORIGIN - 1;
        self.max_i = ORIGIN + 1;
        self.max_j = ORIGIN + 1;
    }

    pub fn occupied(&self, c: usize) -> bool {
        self.lo[c] > 8
    }
    pub fn solid(&self, c: usize) -> bool {
        self.lo[c] > 8 || self.flags[c] & (BUMP | CLIFF | NOGO) != 0
    }
    pub fn free(&self, c: usize) -> bool {
        self.lo[c] < -3 && !self.solid(c)
    }
    pub fn unknown(&self, c: usize) -> bool {
        self.lo[c] >= -3 && self.lo[c] <= 8
    }

    fn grow(&mut self, i: i32, j: i32) {
        self.min_i = self.min_i.min(i);
        self.min_j = self.min_j.min(j);
        self.max_i = self.max_i.max(i);
        self.max_j = self.max_j.max(j);
    }

    /// One lidar return: the cells crossed become freer, the end more solid.
    pub fn ray(&mut self, ox: f32, oy: f32, ex: f32, ey: f32) {
        let (ei, ej) = to_cell(ex, ey);
        if !inside(ei, ej) {
            return;
        }
        let len = hypotf(ex - ox, ey - oy);
        // Stop short of the end so that range noise does not erase thin legs.
        let free_len = len - 0.06;
        let steps = (free_len / (RES * 0.8)) as i32;
        let mut last = usize::MAX;
        for k in 0..steps {
            let t = k as f32 * RES * 0.8 / len;
            let (i, j) = to_cell(ox + (ex - ox) * t, oy + (ey - oy) * t);
            if !inside(i, j) {
                break;
            }
            let c = idx(i, j);
            if c != last {
                self.lo[c] = self.lo[c].saturating_sub(2).max(-30);
                last = c;
            }
        }
        let c = idx(ei, ej);
        self.lo[c] = (self.lo[c] as i32 + 9).min(50) as i8;
        self.grow(ei, ej);
    }

    pub fn mark_disc(&mut self, x: f32, y: f32, r: f32, bit: u8) {
        let n = (r / RES) as i32 + 1;
        let (ci, cj) = to_cell(x, y);
        for j in cj - n..=cj + n {
            for i in ci - n..=ci + n {
                if inside(i, j) {
                    let (px, py) = centre(idx(i, j));
                    if hypotf(px - x, py - y) <= r {
                        self.flags[idx(i, j)] |= bit;
                        self.grow(i, j);
                    }
                }
            }
        }
    }

    /// The robot's body was here, so it is floor: free unknown cells.
    pub fn stamp_free(&mut self, x: f32, y: f32, radius: f32) {
        let (ci, cj) = to_cell(x, y);
        let n = (radius / RES) as i32;
        for j in cj - n..=cj + n {
            for i in ci - n..=ci + n {
                if inside(i, j) && (i - ci) * (i - ci) + (j - cj) * (j - cj) <= n * n {
                    let c = idx(i, j);
                    if self.lo[c] > -8 {
                        self.lo[c] -= 1;
                    }
                    self.grow(i, j);
                }
            }
        }
    }

    pub fn bounds(&self) -> (i32, i32, i32, i32) {
        (
            (self.min_i - 8).max(1),
            (self.min_j - 8).max(1),
            (self.max_i + 8).min(N as i32 - 2),
            (self.max_j + 8).min(N as i32 - 2),
        )
    }

    /// Chamfer distance to the nearest solid cell.
    pub fn update_clearance(&mut self) {
        let (i0, j0, i1, j1) = self.bounds();
        for j in j0 - 1..=j1 + 1 {
            for i in i0 - 1..=i1 + 1 {
                let c = idx(i, j);
                self.clr[c] = if self.solid(c) { 0 } else { 60 };
            }
        }
        for j in j0..=j1 {
            for i in i0..=i1 {
                let c = idx(i, j);
                let v = self.clr[c]
                    .min(self.clr[c - 1] + 3)
                    .min(self.clr[c - N] + 3)
                    .min(self.clr[c - N - 1] + 4)
                    .min(self.clr[c - N + 1] + 4);
                self.clr[c] = v;
            }
        }
        for j in (j0..=j1).rev() {
            for i in (i0..=i1).rev() {
                let c = idx(i, j);
                let v = self.clr[c]
                    .min(self.clr[c + 1] + 3)
                    .min(self.clr[c + N] + 3)
                    .min(self.clr[c + N + 1] + 4)
                    .min(self.clr[c + N - 1] + 4);
                self.clr[c] = v;
            }
        }
    }
}
