// SPDX-License-Identifier: Apache-2.0
//! One sample of the scanner: the ray from the lens to the first surface, in
//! the plan of a grid or in space.

use super::*;

impl Lidar {
    /// DDA entry distance in metres. Only the first occupied face returns
    /// light. Unknown space terminates the visible beam without a return.
    pub(super) fn cast(&self, origin: [f64; 2], dir: [f64; 2]) -> (f64, bool) {
        self.cast_until(origin, dir, self.sensor.range)
    }

    pub(super) fn cast_until(&self, origin: [f64; 2], dir: [f64; 2], max: f64) -> (f64, bool) {
        let axis = |p: f64, d: f64| {
            let i = (p / self.cell).floor() as isize;
            let step = if d < 0.0 { -1 } else { 1 };
            let edge = (i as f64 + if d < 0.0 { 0.0 } else { 1.0 }) * self.cell;
            let next = if d == 0.0 {
                f64::INFINITY
            } else {
                ((edge - p) / d).max(0.0)
            };
            (i, step, next, self.cell / d.abs())
        };
        let (mut x, sx, mut tx, dx) = axis(origin[0], dir[0]);
        let (mut y, sy, mut ty, dy) = axis(origin[1], dir[1]);
        let mut entry = 0.0;
        loop {
            match self.tile(x, y) {
                b'#' => return (entry, true),
                b'?' => return (entry, false),
                _ => {}
            }
            entry = tx.min(ty);
            if entry > max {
                return (max, false);
            }
            // Cross both faces together at a shared corner, skipping cells
            // that the ideal ray only grazes at a single point.
            let boundary = entry + 8.0 * f64::EPSILON * entry.max(1.0);
            if tx <= boundary {
                x += sx;
                tx += dx;
            }
            if ty <= boundary {
                y += sy;
                ty += dy;
            }
        }
    }

    /// One sample from a scanner whose turntable axis stands at
    /// `[x, y, heading]`. The beam leaves the lens (see [`Sensor::lens`]),
    /// so a target's bearing from the axis depends on its range. The echo's
    /// distance is from the lens, as the robot's software takes it.
    pub(super) fn ray(&self, tick: u64, bin: u64, [x, y, yaw]: [f64; 3]) -> Ray {
        let angle = self.sensor.beam_angle_at(yaw, bin, self.spin());
        let (dy, dx) = angle.sin_cos();
        let origin = if self.sensor.lens[0] == 0.0 {
            [x, y]
        } else {
            let off = self.sensor.lens_offset(angle);
            [x + off[0], y + off[1]]
        };
        if self.blocked(bin) {
            return level(tick, bin, origin);
        }
        let (extent, hit) = self.cast(origin, [dx, dy]);
        if hit && self.cap.returning(bin, &self.sensor, self.spin(), extent) {
            return level(tick, bin, origin);
        }
        Ray {
            bend: Bend::default(),
            blocked: false,
            tick,
            bin,
            origin: [origin[0], origin[1], 0.0],
            end: [origin[0] + dx * extent, origin[1] + dy * extent, 0.0],
            distance: if hit && extent >= self.sensor.range_min {
                extent
            } else {
                0.0
            },
        }
    }

    /// [`Self::ray`] at the height of the lens.
    fn flat_ray(&self, tick: u64, bin: u64, scanner: [f64; 3], at: &Placement) -> Ray {
        let mut ray = self.ray(tick, bin, scanner);
        ray.origin[2] = at.scanner_z + self.ground_z;
        ray.end[2] = ray.origin[2];
        ray
    }

    pub(super) fn sample(&self, tick: u64, bin: u64, scanner: [f64; 3], at: &Placement) -> Ray {
        let level = self.sensor.elevation == 0.0;
        let mut ray =
            if level && self.mesh().is_none() && self.skins.is_empty() && self.dock.is_none() {
                self.flat_ray(tick, bin, scanner, at)
            } else {
                self.ray_3d(tick, bin, scanner, at)
            };
        if (self.sensor.beam.is_some() || !self.panes().is_empty()) && !self.blocked(bin) {
            self.receive(&mut ray, scanner, at);
        }
        if self.dark {
            (ray.blocked, ray.distance, ray.end, ray.bend) =
                (true, 0.0, ray.origin, Bend::default());
        }
        ray
    }

    /// Where the beam of `bin` leaves the lens and where it points, in the
    /// map, as the beam's own elevation and the body's roll and pitch give it.
    /// `[x, y, yaw]` is the turntable axis.
    pub(super) fn aim(
        &self,
        bin: u64,
        [x, y, yaw]: [f64; 3],
        at: &Placement,
    ) -> ([f64; 3], [f64; 3]) {
        let angle = self.sensor.beam_angle_at(yaw, bin, self.spin());
        let (dy, dx) = angle.sin_cos();
        let off = self.sensor.lens_offset(angle);
        let [roll, pitch] = at.tilt;
        // The turntable's plane turned by the body's tilt about its own
        // heading: Rz(yaw) Ry(pitch) Rx(roll) Rz(-yaw), the identity when
        // level.
        let tilt = |v: [f64; 3]| -> [f64; 3] {
            if roll == 0.0 && pitch == 0.0 {
                return v;
            }
            let (sy, cy) = yaw.sin_cos();
            let (sp, cp) = pitch.sin_cos();
            let (sr, cr) = roll.sin_cos();
            let b = [cy * v[0] + sy * v[1], -sy * v[0] + cy * v[1], v[2]];
            let b = [b[0], cr * b[1] - sr * b[2], sr * b[1] + cr * b[2]];
            let b = [cp * b[0] + sp * b[2], b[1], -sp * b[0] + cp * b[2]];
            [cy * b[0] - sy * b[1], sy * b[0] + cy * b[1], b[2]]
        };
        let lens = tilt([off[0], off[1], 0.0]);
        let origin = [
            x + lens[0],
            y + lens[1],
            at.scanner_z + self.ground_z + lens[2],
        ];
        let (up, along) = self.sensor.elevation.sin_cos();
        (origin, tilt([along * dx, along * dy, up]))
    }

    /// How far a ray goes before it meets something solid to light, at most
    /// `max`, and whether that returns light. Glass is not asked (see `glass`).
    pub(super) fn first_surface(
        &self,
        tick: u64,
        origin: [f64; 3],
        dir: [f64; 3],
        max: f64,
    ) -> (f64, bool) {
        let (bound, rigid_hit) = if let Some(mesh) = self.mesh() {
            mesh.ray(origin, dir, max)
                .map_or((max, false), |t| (t, true))
        } else {
            // Grid columns stop a tilted beam at the same plan position.
            // Unknown cells limit its extent but return no light.
            let scale = dir[0].hypot(dir[1]);
            if scale == 0. {
                (max, false)
            } else {
                let (d, hit) = self.cast_until(
                    [origin[0], origin[1]],
                    [dir[0] / scale, dir[1] / scale],
                    max,
                );
                ((d / scale).min(max), hit && d <= max * scale)
            }
        };
        let (bound, rigid_hit) = if self.dock.is_some() {
            let world = self.world_in_map().inverse();
            let p = world * rapier3d_f64::prelude::Vector::from(origin);
            let d = world.rotation * rapier3d_f64::prelude::Vector::from(dir);
            self.dock_ray(p.into(), d.into(), bound)
                .map_or((bound, rigid_hit), |t| (t, true))
        } else {
            (bound, rigid_hit)
        };
        let soft = self.skin_ray(tick, origin, dir, bound);
        soft.map_or((bound, rigid_hit), |t| (t, true))
    }

    /// [`Self::ray`] in a scene with a mesh, a dock or soft bodies: the same
    /// bin, beam angle and lens, from the lens's position in space along the
    /// beam, against every layer of the mesh. On a level body the beam's plan
    /// direction is exactly the grid ray's. The ray reports the lens and the
    /// point hit (or the end of the range), and the distance along the beam.
    pub(super) fn ray_3d(&self, tick: u64, bin: u64, scanner: [f64; 3], at: &Placement) -> Ray {
        let (origin, dir) = self.aim(bin, scanner, at);
        let covered = Ray {
            tick,
            bin,
            origin,
            end: origin,
            distance: 0.,
            bend: Bend::default(),
            blocked: true,
        };
        if self.blocked(bin) {
            return covered;
        }
        let (extent, hit) = self.first_surface(tick, origin, dir, self.sensor.range);
        if hit && self.cap.returning(bin, &self.sensor, self.spin(), extent) {
            return covered;
        }
        Ray {
            bend: Bend::default(),
            blocked: false,
            tick,
            bin,
            origin,
            end: std::array::from_fn(|i| origin[i] + dir[i] * extent),
            distance: if hit && extent >= self.sensor.range_min {
                extent
            } else {
                0.0
            },
        }
    }
}

/// The sample of a covered bin of the flat grid, its height still to be given.
fn level(tick: u64, bin: u64, [x, y]: [f64; 2]) -> Ray {
    let origin = [x, y, 0.0];
    Ray {
        tick,
        bin,
        origin,
        end: origin,
        distance: 0.,
        bend: Bend::default(),
        blocked: true,
    }
}
