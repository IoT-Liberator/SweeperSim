// SPDX-License-Identifier: Apache-2.0
//! The search for the offset at which a turn's rays fit the field best, and the
//! tests that refuse it.

use super::{
    grid::{Field, CELL},
    Pose, Ray,
};
use std::collections::{BTreeMap, BTreeSet};

/// Offsets are millimetres and quarter degrees. Integer coordinates keep
/// overlapping fine boxes on the same lattice and specify the tie order.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
struct Offset {
    yaw: i32,
    y: i32,
    x: i32,
}

impl Offset {
    fn distinct(self, other: Self) -> bool {
        (self.x - other.x).pow(2) + (self.y - other.y).pow(2) >= 100_i32.pow(2)
            || (self.yaw - other.yaw).abs() >= 8
    }

    fn values(self) -> [f64; 3] {
        [
            f64::from(self.x) / 1000.0,
            f64::from(self.y) / 1000.0,
            (f64::from(self.yaw) / 4.0).to_radians(),
        ]
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Quality {
    pub score: f64,
    pub support: f64,
    pub rival_lead: Option<f64>,
    pub edge: bool,
    pub xy_axes: u8,
    pub yaw_observable: bool,
    pub window_xy_m: f64,
    pub window_yaw_deg: f64,
}

#[derive(Clone, Copy)]
pub(super) struct Window {
    /// Full window bound on the search lattice.
    pub xy: i32,
    pub yaw: i32,
    pub wide: bool,
}

impl Window {
    fn contains(self, dx: f64, dy: f64, yaw: f64) -> bool {
        dx.abs().max(dy.abs()) <= self.xy as f64 / 1000.0 + 1e-12
            && yaw.abs() <= (self.yaw as f64 / 4.0).to_radians() + 1e-12
    }

    fn prior(self, o: Offset) -> i32 {
        let (xy, yaw) = if self.wide {
            (120_i64, 16_i64)
        } else {
            (60, 8)
        };
        let xy2 = xy * xy;
        let yaw2 = yaw * yaw;
        let numerator =
            4 * 256 * (i64::from(o.x * o.x + o.y * o.y) * yaw2 + i64::from(o.yaw * o.yaw) * xy2);
        ((numerator + xy2 * yaw2 / 2) / (xy2 * yaw2)) as i32
    }
}

#[derive(Clone, Copy, Default)]
struct Score {
    raw: i32,
    support: u32,
}

#[derive(Clone, Copy)]
struct Peak {
    o: Offset,
    score: Score,
    prior: i32,
}

impl Peak {
    fn rank(self) -> (i32, i32, Offset) {
        (self.prior - self.score.raw, self.prior, self.o)
    }
}

pub(super) struct Match {
    pub delta: Option<[f64; 3]>,
    pub quality: Quality,
    pub reason: &'static str,
}

fn select(rays: &[Ray], cap: usize) -> Vec<[f64; 2]> {
    let n = rays.len().min(cap);
    (0..n).map(|i| rays[i * rays.len() / n].hit).collect()
}

fn rotate(input: &[[f64; 2]], yaw: f64) -> Vec<[f64; 2]> {
    let (s, c) = yaw.sin_cos();
    input
        .iter()
        .map(|[x, y]| [(c * x - s * y) / CELL, (s * x + c * y) / CELL])
        .collect()
}

fn score(field: &Field, [x, y]: [f64; 2], points: &[[f64; 2]]) -> Score {
    let mut sum = 0;
    let mut support = 0;
    for &[px, py] in points {
        let v = field.sample(x + px, y + py);
        sum += v;
        support += u32::from(v >= 128);
    }
    let n = points.len() as u32;
    Score {
        raw: ((sum * 256 + n / 2) / n) as i32,
        support,
    }
}

fn candidates(window: Window) -> impl Iterator<Item = Offset> {
    (-window.yaw / 4..=window.yaw / 4).flat_map(move |yaw| {
        (-window.xy / 40..=window.xy / 40).flat_map(move |y| {
            (-window.xy / 40..=window.xy / 40).map(move |x| Offset {
                yaw: yaw * 4,
                y: y * 40,
                x: x * 40,
            })
        })
    })
}

/// The best distinct offsets of the coarse lattice, at most four.
fn coarse_seeds(
    field: &Field,
    pose: Pose,
    rays: &[Ray],
    [x, y]: [f64; 2],
    window: Window,
) -> Vec<Offset> {
    let coarse_points = select(rays, 48);
    let mut coarse = Vec::new();
    let mut yaw = i32::MIN;
    let mut points = Vec::new();
    for o in candidates(window) {
        let [dx, dy, da] = o.values();
        if o.yaw != yaw {
            yaw = o.yaw;
            points = rotate(&coarse_points, pose.yaw + da);
        }
        coarse.push(Peak {
            o,
            score: score(field, [x + dx / CELL, y + dy / CELL], &points),
            prior: window.prior(o),
        });
    }
    coarse.sort_unstable_by_key(|p| p.rank());
    let mut seeds: Vec<Offset> = Vec::new();
    for p in &coarse {
        if seeds.iter().all(|&s| p.o.distinct(s)) {
            seeds.push(p.o);
            if seeds.len() == 4 {
                break;
            }
        }
    }
    seeds
}

/// What the fine search and the test for rivals look at: the field, the fine
/// endpoints, the pose searched around and its place in the field.
#[derive(Clone, Copy)]
struct Fine<'a> {
    field: &'a Field,
    points: &'a [[f64; 2]],
    pose: Pose,
    at: [f64; 2],
}

/// Every fine offset around the seeds and the pose itself, scored.
fn fine_peaks(search: Fine, seeds: Vec<Offset>, window: Window) -> Vec<Peak> {
    let Fine {
        field,
        points: fine_points,
        pose,
        at: [x, y],
    } = search;
    let mut offsets = BTreeSet::from([Offset::default()]);
    for seed in seeds {
        for yaw in seed.yaw - 3..=seed.yaw + 3 {
            for iy in -2..=2 {
                for ix in -2..=2 {
                    let o = Offset {
                        yaw,
                        y: seed.y + 10 * iy,
                        x: seed.x + 10 * ix,
                    };
                    if o.yaw.abs() <= window.yaw && o.y.abs().max(o.x.abs()) <= window.xy {
                        offsets.insert(o);
                    }
                }
            }
        }
    }
    let mut rotations = BTreeMap::new();
    let mut fine = Vec::with_capacity(offsets.len());
    for o in offsets {
        let [dx, dy, da] = o.values();
        let endpoints = rotations
            .entry(o.yaw)
            .or_insert_with(|| rotate(fine_points, pose.yaw + da));
        fine.push(Peak {
            o,
            score: score(field, [x + dx / CELL, y + dy / CELL], endpoints),
            prior: window.prior(o),
        });
    }
    fine
}

/// The score of the best offset that is another place than `best`.
fn rival_score(
    search: Fine,
    fine: &[Peak],
    best: Peak,
    weak_axis: Option<[f64; 2]>,
    reject_degenerate: bool,
) -> Option<i32> {
    let Fine {
        field,
        points: fine_points,
        pose,
        at: [x, y],
    } = search;
    let [dx, dy, da] = best.o.values();
    let rival = fine
        .iter()
        .filter(|p| best.o.distinct(p.o))
        .filter(|p| {
            if reject_degenerate {
                return true;
            }
            let [rx, ry, ra] = p.o.values();
            let delta = [rx - dx, ry - dy, ra - da];
            let aligned_ridge = weak_axis.is_some_and(|[a, b]| {
                (delta[0] * b - delta[1] * a).abs() <= 0.02
                    && delta[2].abs() <= 0.75_f64.to_radians()
            });
            if !aligned_ridge {
                return true;
            }
            // A broad corridor can contain many separated lattice samples on the
            // same ridge. Keep real rivals, including repeats separated by a dip.
            let steps = ((delta[0].hypot(delta[1]) / 0.025).ceil() as i32).max(2);
            let floor = best.score.raw.min(p.score.raw) - 3 * 256;
            !(1..steps).all(|i| {
                let f = f64::from(i) / f64::from(steps);
                let d = [dx + f * delta[0], dy + f * delta[1], da + f * delta[2]];
                let rays = rotate(fine_points, pose.yaw + d[2]);
                score(field, [x + d[0] / CELL, y + d[1] / CELL], &rays).raw >= floor
            })
        })
        .map(|p| p.score.raw)
        .max();
    rival
}

pub(super) fn find(
    field: &Field,
    pose: Pose,
    rays: &[Ray],
    window: Window,
    reject_degenerate: bool,
) -> Match {
    let fine_points = select(rays, 96);
    let [x, y] = field.point(pose.x, pose.y);
    let seeds = coarse_seeds(field, pose, rays, [x, y], window);
    let search = Fine {
        field,
        points: &fine_points,
        pose,
        at: [x, y],
    };
    let fine = fine_peaks(search, seeds, window);
    let best = fine
        .iter()
        .min_by_key(|p| p.rank())
        .copied()
        .unwrap_or(Peak {
            o: Offset::default(),
            score: Score::default(),
            prior: 0,
        });
    let [dx, dy, da] = best.o.values();
    let edge = best.o.x.abs().max(best.o.y.abs()) == window.xy || best.o.yaw.abs() == window.yaw;
    let mut q = Quality {
        score: best.score.raw as f64 / 256.0,
        support: best.score.support as f64 / fine_points.len() as f64,
        rival_lead: None,
        edge,
        window_xy_m: window.xy as f64 / 1000.0,
        window_yaw_deg: window.yaw as f64 / 4.0,
        ..Quality::default()
    };
    let failed = |quality, reason| Match {
        delta: None,
        quality,
        reason,
    };
    if edge {
        return failed(q, "search_edge");
    }
    if q.support < 0.55 || best.score.raw < 110 * 256 {
        return failed(q, "low_support");
    }

    let raw = |dx: f64, dy: f64, points: &[[f64; 2]]| {
        score(field, [x + dx / CELL, y + dy / CELL], points).raw
    };
    let points = rotate(&fine_points, pose.yaw + da);
    let loss = |dx: f64, dy: f64| f64::from(best.score.raw - raw(dx, dy, &points));
    let step = 0.05;
    let diagonal = step * std::f64::consts::FRAC_1_SQRT_2;
    let curvature = |a, b| (loss(dx + a, dy + b) + loss(dx - a, dy - b)) / 2.0;
    // The common step and 1/2 scale put the second differences in
    // raw score-drop units. Mixed curvature comes from both diagonals.
    let xx = curvature(step, 0.0);
    let yy = curvature(0.0, step);
    let xy = (curvature(diagonal, diagonal) - curvature(diagonal, -diagonal)) / 2.0;
    let radius = ((xx - yy) / 2.0).hypot(xy);
    let mean = (xx + yy) / 2.0;
    let angle = (2.0 * xy).atan2(xx - yy) / 2.0;
    let (b, a) = angle.sin_cos();
    let strong = [a, b];
    let weak = [-b, a];
    let threshold = 3.0 * 256.0;
    let observable = |[a, b]: [f64; 2], eigenvalue| {
        eigenvalue >= threshold
            && [-step, step].into_iter().all(|t| {
                window.contains(dx + t * a, dy + t * b, da)
                    && loss(dx + t * a, dy + t * b) >= threshold
            })
    };
    let strong_ok = observable(strong, mean + radius);
    let weak_ok = observable(weak, mean - radius);
    q.yaw_observable = [-1.0_f64, 1.0].into_iter().all(|a| {
        let yaw = da + a.to_radians();
        window.contains(dx, dy, yaw)
            && best.score.raw - raw(dx, dy, &rotate(&fine_points, pose.yaw + yaw)) >= 3 * 256
    });

    let (qx, qy, weak_axis) = match (strong_ok, weak_ok) {
        (true, true) => {
            q.xy_axes = 2;
            (dx, dy, None)
        }
        (true, false) => {
            q.xy_axes = 1;
            let d = a * dx + b * dy;
            (d * a, d * b, Some(weak))
        }
        (false, true) => {
            q.xy_axes = 1;
            let d = -b * dx + a * dy;
            (-d * b, d * a, Some(strong))
        }
        (false, false) => (0.0, 0.0, None),
    };
    let rival = rival_score(search, &fine, best, weak_axis, reject_degenerate);
    q.rival_lead = rival.map(|r| f64::from(best.score.raw - r) / 256.0);
    if rival.is_some_and(|r| best.score.raw - r < 5 * 256) {
        return failed(q, "rival");
    }
    if reject_degenerate && (q.xy_axes != 2 || !q.yaw_observable) {
        return failed(q, "degenerate");
    }
    if q.xy_axes == 0 && !q.yaw_observable {
        return failed(q, "unobservable");
    }
    let qa = if q.yaw_observable { da } else { 0.0 };
    if (qx, qy, qa) != (dx, dy, da) {
        let projected = score(
            field,
            [x + qx / CELL, y + qy / CELL],
            &rotate(&fine_points, pose.yaw + qa),
        );
        if projected.support as f64 / (fine_points.len() as f64) < 0.55 || projected.raw < 110 * 256
        {
            return failed(q, "projected_support");
        }
    }
    Match {
        delta: Some([qx, qy, qa]),
        quality: q,
        reason: if q.xy_axes == 2 && q.yaw_observable {
            "match"
        } else {
            "projected"
        },
    }
}
