// SPDX-License-Identifier: Apache-2.0
//! Dead reckoning from encoders and gyro, corrected by matching each lidar
//! revolution against the grid; global search after being moved.
use crate::geom::*;
use crate::io::Ray;
use crate::map::*;
use crate::proto::{flag, Status};
use crate::robot::Body;

pub const SCAN_MAX: usize = 400;

#[derive(Clone, Copy, Default)]
pub struct Point {
    pub x: f32,
    pub y: f32,
    pub ox: f32,
    pub oy: f32,
}

pub struct Slam {
    pub pose: Pose,
    pulses: [i32; 2],
    yaw_urad: i32,
    primed: bool,
    pub gyro_bias: f32,
    still_s: f32,
    bias_sum: f32,
    bias_s: f32,
    /// Returns of the current revolution, world frame.
    pub scan: [Point; SCAN_MAX],
    pub scan_len: usize,
    scan_at: u64,
    /// Live returns by bearing bin: world point and time.
    pub live: [(f32, f32, u64); 360],
    pub quality: f32,
    pub bad_scans: u32,
    pub travelled: f32,
    /// Smoothed acceleration on x and y, mm/s².
    lean: (f32, f32),
    pub tilt: f32,
}

/// Occupancy in 0..1 at a world point, bilinear between cell centres.
fn occ(m: &Map, x: f32, y: f32) -> f32 {
    let (u, v) = (x / RES - 0.5, y / RES - 0.5);
    let (fu, fv) = (floorf(u), floorf(v));
    let (i, j) = (fu as i32 + (N / 2) as i32, fv as i32 + (N / 2) as i32);
    if !inside(i, j) || !inside(i + 1, j + 1) {
        return 0.0;
    }
    let c = idx(i, j);
    let p = |c: usize| (m.lo[c].max(0) as f32 / 30.0).min(1.0);
    let (a, b) = (u - fu, v - fv);
    (p(c) * (1.0 - a) + p(c + 1) * a) * (1.0 - b) + (p(c + N) * (1.0 - a) + p(c + N + 1) * a) * b
}

impl Slam {
    pub fn init(&mut self) {
        self.pose = Pose::default();
        self.primed = false;
        self.scan_len = 0;
        self.live = [(0.0, 0.0, 0); 360];
        self.quality = 1.0;
    }

    /// Dead reckoning from one report to the next, `dt` seconds apart.
    pub fn odometry(&mut self, body: &Body, s: &Status, dt: f32, commanded_still: bool) {
        if !self.primed {
            (self.pulses, self.yaw_urad, self.primed) = (s.pulses, s.yaw_urad, true);
        }
        let d: [f32; 2] = core::array::from_fn(|i| s.pulses[i].wrapping_sub(self.pulses[i]) as f32 * body.pulse_m);
        let dyaw = s.yaw_urad.wrapping_sub(self.yaw_urad) as f32 * 1e-6;
        (self.pulses, self.yaw_urad) = (s.pulses, s.yaw_urad);
        let dropped = s.flags & (flag::DROP_LEFT | flag::DROP_RIGHT) != 0;
        let still = commanded_still && d == [0.0; 2] && s.gyro_mrad.unsigned_abs() < 80 && !dropped;
        if still {
            // the gyro's bias is its mean rate at rest
            self.still_s += dt;
            if self.still_s > 0.3 {
                self.bias_sum += dyaw;
                self.bias_s += dt;
                if self.bias_s >= 0.5 {
                    self.gyro_bias = self.bias_sum / self.bias_s;
                    (self.bias_sum, self.bias_s) = (0.0, 0.0);
                }
            }
        } else {
            (self.still_s, self.bias_sum, self.bias_s) = (0.0, 0.0, 0.0);
        }
        let dth = if still { 0.0 } else { dyaw - self.gyro_bias * dt };
        let ds = (d[0] + d[1]) / 2.0;
        let mid = self.pose.th + dth / 2.0;
        self.pose.x += ds * cosf(mid);
        self.pose.y += ds * sinf(mid);
        self.pose.th += dth;
        self.travelled += fabsf(ds);
        // Gravity showing on x or y means the body is pitched or rolled. Each
        // axis is smoothed on its own, so that shaking cancels out.
        self.lean.0 += (s.accel_mm_s2[0] as f32 - self.lean.0) * 0.1;
        self.lean.1 += (s.accel_mm_s2[1] as f32 - self.lean.1) * 0.1;
        self.tilt = hypotf(self.lean.0, self.lean.1) / 9810.0;
    }

    /// Store new rays. True when a revolution's worth is ready.
    pub fn rays(&mut self, t_us: u64, rays: &[Ray]) -> bool {
        for r in rays {
            let bin = (((r.angle.to_degrees() + 720.0) as usize) % 360).min(359);
            if r.metres <= 0.0 {
                self.live[bin].2 = 0;
                continue;
            }
            let (ox, oy) = self.pose.apply(r.lens.0, r.lens.1);
            let a = self.pose.th + r.angle;
            let (x, y) = (ox + r.metres * cosf(a), oy + r.metres * sinf(a));
            self.live[bin] = (x, y, t_us);
            if self.scan_len < SCAN_MAX {
                self.scan[self.scan_len] = Point { x, y, ox, oy };
                self.scan_len += 1;
            }
        }
        if t_us.saturating_sub(self.scan_at) >= 200_000 {
            self.scan_at = t_us;
            return true;
        }
        false
    }

    /// Transform a point of this scan by a correction about the robot.
    fn moved(&self, p: &Point, dx: f32, dy: f32, s: f32, c: f32) -> (f32, f32) {
        let (rx, ry) = (p.x - self.pose.x, p.y - self.pose.y);
        (self.pose.x + dx + c * rx - s * ry, self.pose.y + dy + s * rx + c * ry)
    }

    fn score(&self, m: &Map, dx: f32, dy: f32, dth: f32, stride: usize) -> f32 {
        let (s, c) = (sinf(dth), cosf(dth));
        let mut sum = 0.0;
        let mut k = 0;
        while k < self.scan_len {
            let (x, y) = self.moved(&self.scan[k], dx, dy, s, c);
            sum += occ(m, x, y);
            k += stride;
        }
        sum * stride as f32 / self.scan_len.max(1) as f32
    }

    /// Hill climb around the predicted pose; returns (dx, dy, dth, score).
    fn refine(&self, m: &Map, mut step: f32, mut astep: f32, rounds: u32, prior: f32) -> (f32, f32, f32, f32) {
        let mut b = (0.0f32, 0.0f32, 0.0f32);
        let value = |d: (f32, f32, f32)| {
            self.score(m, d.0, d.1, d.2, 1) - prior * ((d.0 * d.0 + d.1 * d.1) * 20.0 + d.2 * d.2 * 12.0)
        };
        let mut best = value(b);
        for _ in 0..rounds {
            let mut improved = false;
            for n in [
                (step, 0.0, 0.0),
                (-step, 0.0, 0.0),
                (0.0, step, 0.0),
                (0.0, -step, 0.0),
                (0.0, 0.0, astep),
                (0.0, 0.0, -astep),
            ] {
                let t = (b.0 + n.0, b.1 + n.1, b.2 + n.2);
                let v = value(t);
                if v > best + 1e-5 {
                    best = v;
                    b = t;
                    improved = true;
                }
            }
            if !improved {
                step *= 0.5;
                astep *= 0.5;
                if step < 0.003 {
                    break;
                }
            }
        }
        (b.0, b.1, b.2, self.score(m, b.0, b.1, b.2, 1))
    }

    fn apply(&mut self, dx: f32, dy: f32, dth: f32) {
        let (s, c) = (sinf(dth), cosf(dth));
        for k in 0..self.scan_len {
            let p = self.scan[k];
            let (x, y) = self.moved(&p, dx, dy, s, c);
            let (ox, oy) = self.moved(&Point { x: p.ox, y: p.oy, ox: 0.0, oy: 0.0 }, dx, dy, s, c);
            self.scan[k] = Point { x, y, ox, oy };
        }
        self.pose.x += dx;
        self.pose.y += dy;
        self.pose.th += dth;
    }

    /// Match the collected revolution, correct the pose and draw it.
    pub fn update(&mut self, m: &mut Map, yaw_rate: f32) {
        let fast = fabsf(yaw_rate) > 0.7;
        let tilted = self.tilt > 0.05;
        if self.scan_len > 60 && !tilted {
            // how much of this scan lands on known walls at all
            let (dx, dy, dth, q) = self.refine(m, 0.04, 0.025, 24, 0.12);
            self.quality += (q - self.quality) * 0.2;
            if q > 0.25 && !fast {
                let gain = if q > 0.45 { 0.55 } else { 0.3 };
                self.apply(dx.clamp(-0.08, 0.08) * gain, dy.clamp(-0.08, 0.08) * gain, dth.clamp(-0.05, 0.05) * gain);
                self.bad_scans = 0;
            } else if q < 0.2 {
                self.bad_scans += 1;
            }
            // Draw only scans that agree with the map, or reach new ground.
            let trust = !fast && (q > 0.3 || self.bad_scans > 15);
            if trust {
                for k in 0..self.scan_len {
                    let p = self.scan[k];
                    m.ray(p.ox, p.oy, p.x, p.y);
                }
            }
        }
        self.scan_len = 0;
    }

    /// Draw without matching (the very first revolutions).
    pub fn seed(&mut self, m: &mut Map) {
        for k in 0..self.scan_len {
            let p = self.scan[k];
            m.ray(p.ox, p.oy, p.x, p.y);
        }
        self.scan_len = 0;
    }

    /// Search the whole map for where the current scan (robot at rest) fits.
    /// On success the pose is replaced and the score returned.
    pub fn relocalize(&mut self, m: &Map, scan: &[(f32, f32)]) -> Option<f32> {
        if scan.len() < 80 {
            return None;
        }
        const KEEP: usize = 24;
        let mut top = [(0.0f32, Pose::default()); KEEP];
        let (i0, j0, i1, j1) = m.bounds();
        let stride = (scan.len() / 60).max(1);
        // occupancy dilated by one cell makes the coarse step safe
        let near = |x: f32, y: f32| -> f32 {
            let (i, j) = to_cell(x, y);
            if !inside(i, j) || !inside(i + 1, j + 1) || !inside(i - 1, j - 1) {
                return 0.0;
            }
            let c = idx(i, j);
            if m.lo[c] > 8 {
                1.0
            } else if m.lo[c + 1] > 8 || m.lo[c - 1] > 8 || m.lo[c + N] > 8 || m.lo[c - N] > 8 {
                0.7
            } else {
                0.0
            }
        };
        let mut j = j0;
        while j <= j1 {
            let mut i = i0;
            while i <= i1 {
                let c = idx(i, j);
                if m.free(c) && m.clr[c] >= m.clr_body - 2 {
                    let (x, y) = centre(c);
                    for a in 0..72 {
                        let th = a as f32 * (core::f32::consts::TAU / 72.0);
                        let p = Pose { x, y, th };
                        let (s, cs) = (sinf(th), cosf(th));
                        let (mut sum, mut n, mut k) = (0.0, 0, 0);
                        while k < scan.len() {
                            let (px, py) = scan[k];
                            sum += near(p.x + cs * px - s * py, p.y + s * px + cs * py);
                            n += 1;
                            k += stride;
                        }
                        let v = sum / n as f32;
                        let mut low = 0;
                        for t in 1..KEEP {
                            if top[t].0 < top[low].0 {
                                low = t;
                            }
                        }
                        if v > top[low].0 {
                            top[low] = (v, p);
                        }
                    }
                }
                i += 4;
            }
            j += 4;
        }
        let saved = self.pose;
        let mut best = (0.0, saved);
        for &(v, p) in top.iter() {
            if v <= 0.0 {
                continue;
            }
            self.pose = p;
            self.scan_len = scan.len().min(SCAN_MAX);
            for k in 0..self.scan_len {
                let (x, y) = p.apply(scan[k].0, scan[k].1);
                self.scan[k] = Point { x, y, ox: p.x, oy: p.y };
            }
            let (dx, dy, dth, q) = self.refine(m, 0.08, 0.04, 40, 0.0);
            if q > best.0 {
                best = (q, Pose { x: p.x + dx, y: p.y + dy, th: p.th + dth });
            }
        }
        self.scan_len = 0;
        if best.0 > 0.45 {
            self.pose = best.1;
            self.quality = best.0;
            self.bad_scans = 0;
            Some(best.0)
        } else {
            self.pose = saved;
            None
        }
    }
}
