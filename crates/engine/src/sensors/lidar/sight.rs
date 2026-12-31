// SPDX-License-Identifier: Apache-2.0
//! What a ray or a line of sight meets beside the scene's walls, for the
//! scanner and the infrared beacon alike: the dock and the soft bodies.

use super::*;

impl Lidar {
    /// First dock surface along a world ray. Shared by the LDS and the
    /// wall-following sensor. The dock has the same pose as in the solver.
    pub(crate) fn dock_ray(&self, origin: [f64; 3], dir: [f64; 3], max: f64) -> Option<f64> {
        use rapier3d_f64::prelude::{Cuboid, Ray, RayCast, Vector};
        let dock = self.dock.as_ref()?;
        let ray = Ray::new(origin.into(), dir.into());
        dock.walls
            .iter()
            .chain([&dock.plate])
            .filter_map(|b| {
                Cuboid::new(Vector::from(b.size) * 0.5).cast_ray(&b.pose, &ray, max, true)
            })
            .reduce(f64::min)
    }

    /// Scanner and beacon sample the same moving, deforming occluders.
    pub(super) fn skin_ray(
        &self,
        tick: u64,
        origin: [f64; 3],
        dir: [f64; 3],
        bound: f64,
    ) -> Option<f64> {
        self.skins
            .iter()
            .enumerate()
            .filter_map(|(i, skin)| {
                let from = self.before.get(i).unwrap_or(skin);
                let u = (tick.saturating_sub(self.skin_start) as f64 / crate::physics::SPAN as f64)
                    .min(1.);
                skin.ray_between(from, u, origin.into(), dir.into(), bound)
            })
            .reduce(f64::min)
    }

    /// Visibility between two world points at a transmitted edge. The
    /// emitter is part of the dock itself. Use the actual scene geometry
    /// between it and the receiver, independent of scanner range or spin.
    pub(crate) fn ir_clear(&self, tick: u64, from: [f64; 3], to: [f64; 3]) -> bool {
        use rapier3d_f64::prelude::{Cuboid, Pose, Ray, RayCast, Rotation, Vector};
        let map = self.world_in_map();
        let start = Vector::from(from);
        let delta = Vector::from(to) - start;
        let Some(dir) = delta.try_normalize() else {
            return true;
        };
        let distance = delta.length();
        let p = map * start;
        let d = map.rotation * dir;
        if let Some(mesh) = self.mesh() {
            if mesh.ray(p.into(), d.into(), distance).is_some() {
                return false;
            }
        } else {
            let length = d.x.hypot(d.y);
            if length > 0. {
                let max = distance * length;
                let (t, _) = self.cast_until([p.x, p.y], [d.x / length, d.y / length], max);
                if t < max {
                    return false;
                }
            }
            if let Some(surface) = self.relief() {
                let ray = Ray::new(start, dir);
                let pose = |b: &crate::physics::dynamics::Block| {
                    Pose::from_parts(b.center.into(), Rotation::from_rotation_z(b.yaw))
                };
                for b in &surface.fixtures {
                    if Cuboid::new(b.half.into())
                        .cast_ray(&pose(b), &ray, distance, true)
                        .is_some()
                    {
                        return false;
                    }
                }
                for (b, run, high_right) in &surface.thresholds {
                    if from[2].min(to[2]) > b.center[2] + b.half[2] {
                        continue;
                    }
                    if b.threshold_shape(*run, *high_right)
                        .and_then(|shape| shape.cast_ray(&pose(b), &ray, distance, true))
                        .is_some()
                    {
                        return false;
                    }
                }
                for ([x, y], [u, v], z) in surface.platform_bounds() {
                    let half = Vector::new(u - x, v - y, z) * 0.5;
                    let pose = Pose::from_translation(Vector::new(x, y, 0.) + half);
                    if Cuboid::new(half)
                        .cast_ray(&pose, &Ray::new(p, d), distance, true)
                        .is_some()
                    {
                        return false;
                    }
                }
            }
        }
        self.skin_ray(tick, p.into(), d.into(), distance).is_none()
    }
}
