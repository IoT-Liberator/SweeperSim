// SPDX-License-Identifier: Apache-2.0
//! Surfaces with a finish, and glass. The scene says where a thing has a
//! finish the format names (`<finish>`) or stands a pane (`<glass>`), the
//! scanner's description what that does to its rays: the share that brings
//! nothing back, by distance and angle of incidence, and how much farther than
//! the surface it reads. A sample takes the finish that its true end lies in,
//! and, if it came back through a pane or by way of it, what the scanner loses
//! at [`GLASS`]. What the scanner says nothing about is as if it had no
//! finish.

use super::*;
use crate::sensors::noise::uniform;

/// The name under which a description says what its scanner loses at glass.
/// No finish of a scene: a scene says where glass is with `<glass>`.
pub(crate) const GLASS: &str = "glass";
/// Which streams of random values decide whether a sample is lost.
const LOSS: u64 = 2;
const GLASS_LOSS: u64 = 3;
/// How far a second ray is turned aside to find how the surface runs, rad.
const ASIDE: f64 = 0.002;

/// What one scanner makes of one finish.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Answer {
    pub name: &'static str,
    /// The angles of incidence of the table's columns, rad, ascending.
    pub incidences: Vec<f64>,
    /// For each distance, m, ascending, the share of rays lost in each column.
    pub lost: Vec<(f64, Vec<f64>)>,
    /// How much farther than the surface the scanner reads, m.
    pub offset: f64,
}

/// The two nodes `x` lies between and its place from the first to the second;
/// beyond the ends, the end.
fn between(count: usize, node: impl Fn(usize) -> f64, x: f64) -> (usize, usize, f64) {
    let above = (0..count).find(|&i| node(i) > x).unwrap_or(count);
    if above == 0 || above == count {
        let end = above.min(count - 1);
        return (end, end, 0.0);
    }
    (
        above - 1,
        above,
        (x - node(above - 1)) / (node(above) - node(above - 1)),
    )
}

impl Answer {
    /// The share of rays lost at `distance` m and `incidence` rad, straight
    /// between the table's nodes and held at its edges.
    pub(crate) fn lost_share(&self, distance: f64, incidence: f64) -> f64 {
        if self.lost.is_empty() {
            return 0.0;
        }
        let (near, far, d) = between(self.lost.len(), |i| self.lost[i].0, distance);
        let (low, high, a) = between(self.incidences.len(), |i| self.incidences[i], incidence);
        let row = |i: usize| {
            let row = &self.lost[i].1;
            row[low] + (row[high] - row[low]) * a
        };
        row(near) + (row(far) - row(near)) * d
    }
}

/// No echo of this sample comes back.
fn lose(ray: &mut Ray) {
    ray.distance = 0.0;
    ray.bend = Bend::default();
}

impl Lidar {
    fn answer(&self, name: &str) -> Option<&Answer> {
        self.answers.iter().find(|a| a.name == name)
    }

    /// Give sample number `n`, cast as if every surface were alike, what the
    /// glass on its way and the finish at its end make of it.
    pub(super) fn apply_finish(&self, ray: &mut Ray, n: u64) {
        if ray.distance == 0.0 {
            return;
        }
        if let Some(answer) = self.answer(GLASS) {
            let share = self
                .passed_glass(ray)
                .map(|incidence| answer.lost_share(ray.distance, incidence));
            if share.is_some_and(|share| uniform(self.seed, GLASS_LOSS, n, 0, 0) < share) {
                lose(ray);
                return;
            }
        }
        let Some(ground) = self.ground.as_deref() else {
            return;
        };
        if ground.finishes.is_empty() || self.answers.is_empty() {
            return;
        }
        // Where the light ended, and where its last straight piece began.
        let turns = ray.bend.turns as usize;
        let (from, end) = match turns {
            0 => (ray.origin, ray.end),
            _ => (ray.bend.places[turns - 1], ray.bend.places[turns]),
        };
        let world = self.world_in_map().inverse() * rapier3d_f64::prelude::Vector::from(end);
        let Some(finish) = ground.finishes.iter().rev().find(|f| f.holds(world.into())) else {
            return;
        };
        let Some(answer) = self.answer(finish.name) else {
            return;
        };
        let share = answer.lost_share(ray.distance, self.incidence(ray.tick, from, end));
        if uniform(self.seed, LOSS, n, 0, 0) < share {
            lose(ray);
        } else if answer.offset != 0.0 {
            self.reread(ray, ray.distance + answer.offset);
        }
    }

    /// The angle between the last piece of a path and the normal of the
    /// surface it ends on, as the plan shows it: the surface runs from the end
    /// to where a ray turned a little aside ends, on the side that stays
    /// closer. Head on where neither side meets anything.
    fn incidence(&self, tick: u64, from: [f64; 3], end: [f64; 3]) -> f64 {
        let way: [f64; 3] = std::array::from_fn(|i| end[i] - from[i]);
        let length = way.iter().map(|v| v * v).sum::<f64>().sqrt();
        let dir = way.map(|v| v / length);
        [-ASIDE, ASIDE]
            .into_iter()
            .filter_map(|aside| {
                let (s, c) = aside.sin_cos();
                let turned = [c * dir[0] - s * dir[1], s * dir[0] + c * dir[1], dir[2]];
                let (far, hit) = self.first_surface(tick, from, turned, self.sensor.range);
                hit.then(|| {
                    (
                        far,
                        [
                            from[0] + turned[0] * far - end[0],
                            from[1] + turned[1] * far - end[1],
                        ],
                    )
                })
            })
            .min_by(|a, b| (a.0 - length).abs().total_cmp(&(b.0 - length).abs()))
            .map_or(0.0, |(_, [x, y])| {
                // The share of the surface's run that lies along the ray.
                let along = (x * dir[0] + y * dir[1]).abs() / (x.hypot(y) * dir[0].hypot(dir[1]));
                along.min(1.0).asin()
            })
    }
}

#[cfg(test)]
mod tests;
