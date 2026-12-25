// SPDX-License-Identifier: Apache-2.0
//! Single-pass thinning of the observed trajectory. Preserve the newest
//! 1024 positions verbatim after 5 mm merging. Every older point removed by
//! the chord test is at most 20 mm from its segment; adjacent kept points
//! span at most a metre of travelled path, except for longer single jumps.
//! Only extremely jagged paths exhaust the 16K display budget, in which
//! case the oldest finalized prefix is halved without thinning recent poses.

pub type Point = [f64; 2];
pub(super) const LIMIT: usize = 16_384;
const RECENT: usize = 1024;
#[derive(Default)]
pub(crate) struct Trail {
    pub points: Vec<Point>,
    decided: usize,
    window: usize,
}
fn distance(a: Point, b: Point) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

impl Trail {
    pub fn push(&mut self, p: Point) -> bool {
        if self
            .points
            .last()
            .is_some_and(|&last| distance(last, p) < 0.005)
        {
            return false;
        }
        self.points.push(p);
        while self.points.len() - self.decided - self.window > RECENT {
            if self.decided == 0 {
                self.decided = 1
            } else if self.window == 0 || self.admits(self.points[self.decided + self.window]) {
                self.window += 1
            } else {
                let end = self.decided + self.window - 1;
                self.points.drain(self.decided..end);
                self.decided += 1;
                self.window = 0;
            }
        }
        if self.points.len() > LIMIT && self.decided > 2 {
            let mut j = 0;
            self.points.retain(|_| {
                let i = j;
                j += 1;
                i % 2 == 0 || i >= self.decided - 1
            });
            self.decided = self.decided / 2 + 1;
        }
        true
    }
    fn admits(&self, b: Point) -> bool {
        let a = self.points[self.decided - 1];
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let denom = dx * dx + dy * dy;
        let mut previous = a;
        let mut along = 0.;
        for &p in &self.points[self.decided..self.decided + self.window] {
            along += distance(p, previous);
            previous = p;
            let f = if denom > 0. {
                (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / denom).clamp(0., 1.)
            } else {
                0.
            };
            let (x, y) = (p[0] - (a[0] + dx * f), p[1] - (a[1] + dy * f));
            if x * x + y * y > 0.02 * 0.02 {
                return false;
            }
        }
        along + distance(previous, b) <= 1.
    }
}
