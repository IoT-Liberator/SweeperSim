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

#[cfg(test)]
mod tests {
    use super::*;

    /// A cleaning of three hours at 5 Hz: lanes back and forth, with noise.
    fn path() -> Vec<Point> {
        let lane = |i: usize| {
            let (k, s) = (i / 200, (i % 200) as f64 * 0.02);
            let x = if k % 2 == 0 { s } else { 4.0 - s };
            let noise = |f: f64| 0.003 * (i as f64 * f).sin();
            [x + noise(1.7), k as f64 * 0.2 + noise(2.3)]
        };
        (0..54_000).map(lane).collect()
    }

    fn off_segment(p: Point, a: Point, b: Point) -> f64 {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let length = dx * dx + dy * dy;
        let t = if length > 0. {
            (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length).clamp(0., 1.)
        } else {
            0.
        };
        distance(p, [a[0] + dx * t, a[1] + dy * t])
    }

    #[test]
    fn a_long_trail_stays_close_to_the_path_and_keeps_its_recent_part() {
        let path = path();
        let mut trail = Trail::default();
        let mut distinct: Vec<Point> = Vec::new();
        for &p in &path {
            if trail.push(p) {
                distinct.push(p);
            }
        }
        let kept = &trail.points;
        assert!(kept.len() <= LIMIT && kept.len() < distinct.len());
        assert_eq!(
            kept[kept.len() - RECENT..],
            distinct[distinct.len() - RECENT..]
        );
        // Every position is near the segment that replaces it.
        let mut i = 0;
        for &p in &distinct {
            if kept.get(i + 1) == Some(&p) {
                i += 1;
            }
            assert!(
                off_segment(p, kept[i], kept[(i + 1).min(kept.len() - 1)]) <= 0.02 + 1e-9,
                "{p:?}"
            );
        }
        for pair in kept[..kept.len() - RECENT].windows(2) {
            assert!(distance(pair[0], pair[1]) <= 1. + 1e-9);
        }
    }
}
