// SPDX-License-Identifier: Apache-2.0
//! The floor under the robot's body: what of a floor plan it can sweep and
//! what a path has swept. Not the floor under its brush.

use std::collections::VecDeque;

/// A floor plan on a grid, rows bottom-up: `#` wall, `?` outside.
#[derive(Clone, Copy, Debug)]
pub struct FloorPlan<'a> {
    pub width: usize,
    pub height: usize,
    pub cell: f64,
    pub grid: &'a [u8],
    /// Cells with no floor or no room, beyond the walls; empty without any.
    pub no_go: &'a [bool],
}

impl FloorPlan<'_> {
    pub fn at(&self, x: f64, y: f64) -> u8 {
        let (i, j) = ((x / self.cell).floor(), (y / self.cell).floor());
        if i < 0.0 || j < 0.0 || i >= self.width as f64 || j >= self.height as f64 {
            return b'?';
        }
        self.grid[j as usize * self.width + i as usize]
    }

    pub fn open(c: u8) -> bool {
        !matches!(c, b'#' | b'?')
    }

    /// Cells whose centre a disc of `radius` can sweep from `start`: the floor
    /// plan shrunk by the radius, flood filled, then grown again. An estimate
    /// from the floor plan alone; furniture that exists only in the mesh and
    /// floor drops are not considered.
    pub fn reachable(&self, start: [f64; 3], radius: f64) -> Vec<bool> {
        let (w, h) = (self.width as isize, self.height as isize);
        let r = (radius / self.cell).ceil() as isize;
        let disc: Vec<(isize, isize)> = (-r..=r)
            .flat_map(|dy| (-r..=r).map(move |dx| (dx, dy)))
            .filter(|(dx, dy)| ((dx * dx + dy * dy) as f64).sqrt() * self.cell <= radius)
            .collect();
        let inside = |x: isize, y: isize| x >= 0 && y >= 0 && x < w && y < h;
        let open = |x: isize, y: isize| {
            inside(x, y)
                && Self::open(self.grid[(y * w + x) as usize])
                && !self.no_go.get((y * w + x) as usize).is_some_and(|b| *b)
        };
        // Body centres that do not overlap anything.
        let fits: Vec<bool> = (0..h)
            .flat_map(|y| (0..w).map(move |x| (x, y)))
            .map(|(x, y)| open(x, y) && disc.iter().all(|(dx, dy)| open(x + dx, y + dy)))
            .collect();
        let mut seen = vec![false; fits.len()];
        let mut queue = VecDeque::new();
        let (sx, sy) = (
            (start[0] / self.cell) as isize,
            (start[1] / self.cell) as isize,
        );
        // The start may touch a wall; take every fitting centre next to it.
        for (dx, dy) in &disc {
            let (x, y) = (sx + dx, sy + dy);
            if inside(x, y) && fits[(y * w + x) as usize] && !seen[(y * w + x) as usize] {
                seen[(y * w + x) as usize] = true;
                queue.push_back((x, y));
            }
        }
        let mut covered = vec![false; fits.len()];
        while let Some((x, y)) = queue.pop_front() {
            for (dx, dy) in &disc {
                let (i, j) = (x + dx, y + dy);
                if open(i, j) {
                    covered[(j * w + i) as usize] = true;
                }
            }
            for (i, j) in [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)] {
                if inside(i, j) && fits[(j * w + i) as usize] && !seen[(j * w + i) as usize] {
                    seen[(j * w + i) as usize] = true;
                    queue.push_back((i, j));
                }
            }
        }
        covered
    }

    /// Cells within `radius` of the path `(t, x, y)`, and when each was first
    /// reached.
    pub fn swept(
        &self,
        path: impl Iterator<Item = (f64, f64, f64)>,
        radius: f64,
    ) -> Vec<Option<f64>> {
        let mut first = vec![None; self.width * self.height];
        let mut last = [f64::MAX; 2];
        for point in path {
            self.sweep(&mut first, &mut last, point, radius, |_| {});
        }
        first
    }

    /// Take [`swept`](Self::swept) on by one point of the path, `last` being the
    /// last point that marked: `new` is told each cell reached for the first
    /// time.
    pub fn sweep(
        &self,
        first: &mut [Option<f64>],
        last: &mut [f64; 2],
        (t, x, y): (f64, f64, f64),
        radius: f64,
        mut new: impl FnMut(usize),
    ) {
        if (x - last[0]).hypot(y - last[1]) < self.cell / 2.0 {
            return;
        }
        *last = [x, y];
        let r = (radius / self.cell).ceil() as i64;
        let (cx, cy) = ((x / self.cell) as i64, (y / self.cell) as i64);
        for j in (cy - r).max(0)..=(cy + r).min(self.height as i64 - 1) {
            for i in (cx - r).max(0)..=(cx + r).min(self.width as i64 - 1) {
                let dx = (i as f64 + 0.5) * self.cell - x;
                let dy = (j as f64 + 0.5) * self.cell - y;
                if dx * dx + dy * dy <= radius * radius {
                    let at = j as usize * self.width + i as usize;
                    if first[at].is_none() {
                        first[at] = Some(t);
                        new(at);
                    }
                }
            }
        }
    }
}
