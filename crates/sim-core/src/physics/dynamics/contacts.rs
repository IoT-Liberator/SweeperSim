// SPDX-License-Identifier: Apache-2.0
//! What the robot touches: wheel load, the bumper switches, wall contact.

use super::*;

impl Dynamics {
    /// The links that touched a mesh's trim layer in the last step, with a
    /// positive normal impulse.
    #[cfg(test)]
    // Read by the macOS-only mesh probe.
    #[cfg_attr(not(target_os = "macos"), allow(dead_code))]
    pub fn trim_contacts(&self) -> Vec<usize> {
        let Some(trim) = self.mesh_trim else {
            return Vec::new();
        };
        self.parts
            .iter()
            .enumerate()
            .filter_map(|(i, parts)| {
                (0..parts.len())
                    .any(|j| {
                        self.manifolds(i, j)
                            .iter()
                            .any(|m| m.other == trim && m.points.iter().any(|p| p.2 > 0.))
                    })
                    .then_some(i)
            })
            .collect()
    }

    /// Every contact point of the robot's colliders with the scene in the
    /// last step that the solver sees (see [`Coverage`] and [`SIDE`]), in
    /// the world frame; for the step probe.
    #[cfg(test)]
    pub fn contact_points(&self) -> Vec<ContactPoint> {
        let mut out = Vec::new();
        for (link, parts) in self.parts.iter().enumerate() {
            for &collider in parts {
                let pose = *self.colliders[collider].position();
                let tread = self.hooks.treads.contains(&collider);
                for pair in self.narrow_phase.contact_pairs_with(collider) {
                    let first = pair.collider1 == collider;
                    let other = if first { pair.collider2 } else { pair.collider1 };
                    for manifold in pair.manifolds() {
                        let normal = if first { -manifold.data.normal } else { manifold.data.normal };
                        if !(normal.length_squared() > 0.5) || (tread && manifold.data.solver_contacts.is_empty()) {
                            continue;
                        }
                        for point in &manifold.points {
                            let local = if first { point.local_p1 } else { point.local_p2 };
                            if !self.hooks.coverage.keeps(collider, local) {
                                continue;
                            }
                            out.push(ContactPoint {
                                link,
                                at: array(pose.transform_point(local)),
                                normal: array(normal),
                                force: point.data.impulse / DT,
                                trim: self.mesh_trim == Some(other),
                            });
                        }
                    }
                }
            }
        }
        out
    }

    /// The contact manifolds of a robot part, `parts[link][part]`, with the
    /// scene as the narrow phase found them at the start of the last step:
    /// the unit normal pointing into the robot, world frame, and the points,
    /// each with its position on the part in the link's frame, its signed
    /// distance (negative when overlapping) and its normal impulse over the
    /// step. A point stays in the frame of the part it lies on, so it does
    /// not travel round with a turning wheel as a world position taken at
    /// the end of the step would. Points the solver does not see (see
    /// [`Coverage`], and a tread's side contacts, [`SIDE`]) are left out.
    pub(super) fn manifolds(&self, link: usize, part: usize) -> Vec<Manifold> {
        let collider = self.parts[link][part];
        let frame = self.part_frames[link][part];
        let tread = self.hooks.treads.contains(&collider);
        let mut out = Vec::new();
        for pair in self.narrow_phase.contact_pairs_with(collider) {
            let first = pair.collider1 == collider;
            let other = if first { pair.collider2 } else { pair.collider1 };
            for manifold in pair.manifolds() {
                // `Hooks` empties a tread's side contacts; a manifold has no
                // solver contacts otherwise only while all of its points lie
                // beyond the contact prediction distance.
                if tread && manifold.data.solver_contacts.is_empty() {
                    continue;
                }
                let normal = if first {
                    -manifold.data.normal
                } else {
                    manifold.data.normal
                };
                // Parry leaves the normal zero when the shapes only just
                // touch at a point.
                if !(normal.length_squared() > 0.5) {
                    continue;
                }
                let points = manifold
                    .points
                    .iter()
                    .filter_map(|point| {
                        let local = if first { point.local_p1 } else { point.local_p2 };
                        self.hooks
                            .coverage
                            .keeps(collider, local)
                            .then(|| (frame.transform_point(local), point.dist, point.data.impulse))
                    })
                    .collect();
                out.push(Manifold {
                    other,
                    normal,
                    points,
                });
            }
        }
        out
    }

    /// Floor load on a link's parts over the last step, N·s, and whether the
    /// link's surface slides over the floor at a loaded support contact. A
    /// support contact is one whose normal is within about 45° of the
    /// vertical. The sliding is that of the link's material at the point of
    /// the part that lies deepest along the contact normal, all at the end
    /// of the step: the part's pose, the link's velocity, and the support
    /// point that pose gives.
    pub(super) fn support(&self, link: usize, parts: impl IntoIterator<Item = usize>) -> (f64, bool) {
        let (mut load, mut slipping) = (0.0, false);
        for part in parts {
            for Manifold { normal, points, .. } in self.manifolds(link, part) {
                if normal.z < SUPPORT {
                    continue;
                }
                let impulse: f64 = points.iter().map(|p| p.2.max(0.0)).sum();
                if impulse <= 0.0 {
                    continue;
                }
                load += impulse;
                let collider = &self.colliders[self.parts[link][part]];
                if let Some(shape) = collider.shape().as_support_map() {
                    let at = shape.support_point(collider.position(), -normal);
                    let v = self.velocity_at(link, at);
                    slipping |= (v - normal * v.dot(normal)).length() > SLIP;
                }
            }
        }
        (load, slipping)
    }

    pub(super) fn state_with_contacts(&self, yaw: f64) -> State {
        let frame = self.frame();
        let (heading, pitch, roll) = frame.rotation.to_euler(EulerRot::ZYX);
        // Keep the heading continuous across the ±π cut.
        let yaw = yaw + (heading - yaw + PI).rem_euclid(TAU) - PI;
        let axle = frame.transform_point(self.axle);

        let wheels = std::array::from_fn(|i| {
            let wheel = &self.wheels[i];
            let (angle, speed) = self.joint(wheel.joint);
            let (load, slipping) = self.support(wheel.link, 0..self.parts[wheel.link].len());
            WheelState {
                angle,
                speed,
                slipping,
                load: load / DT,
            }
        });
        // The deepest contact of the shell's front arc on the side of each
        // switch, by its bearing about the shell's axis.
        let centre = self.part_frames[self.bumper_link]
            .iter()
            .zip(&self.parts[self.bumper_link])
            .find(|(_, &c)| c == self.hooks.coverage.front)
            .map(|(frame, _)| frame.translation)
            .expect("built in new");
        let mut deepest: [Option<(f64, f64)>; 2] = [None; 2];
        for part in 0..self.parts[self.bumper_link].len() {
            for manifold in self.manifolds(self.bumper_link, part) {
                for (at, dist, impulse) in manifold.points {
                    if !(dist <= 0.0 || impulse > 0.0) {
                        continue;
                    }
                    let bearing = (at.y - centre.y).atan2(at.x - centre.x);
                    for (side, [lo, hi]) in self.switches.iter().enumerate() {
                        if *lo <= bearing && bearing <= *hi && deepest[side].is_none_or(|(d, _)| dist < d) {
                            deepest[side] = Some((dist, at.y));
                        }
                    }
                }
            }
        }
        for contact in &self.soft_contacts {
            if let Some((bearing, y)) = contact.shell {
                for (side, [lo, hi]) in self.switches.iter().enumerate() {
                    if *lo <= bearing && bearing <= *hi && deepest[side].is_none_or(|(d, _)| -contact.depth < d) {
                        deepest[side] = Some((-contact.depth, y));
                    }
                }
            }
        }
        let bumper_contact = match deepest {
            // Pressed on both sides at once: the centre, which closes both
            // switches as a shell pushed straight back does.
            [Some(_), Some(_)] => Some(0.0),
            [Some((_, y)), None] | [None, Some((_, y))] => Some(y),
            [None, None] => None,
        };
        let caster_load = self
            .caster_links
            .iter()
            .map(|&link| self.support(link, 0..self.parts[link].len()).0 / DT)
            .sum();
        let obstacle = |h: ColliderHandle| self.colliders.get(h).is_some_and(|c| c.user_data == OBSTACLE);
        let touching = !self.soft_contacts.is_empty() || self.parts.iter().enumerate().any(|(link, parts)| {
            (0..parts.len()).any(|part| {
                self.manifolds(link, part).iter().any(|m| {
                    obstacle(m.other)
                        && m.points.iter().any(|&(_, dist, impulse)| dist <= 0.0 || impulse > 0.0)
                })
            })
        });
        State {
            axle: array(axle),
            origin: array(frame.translation),
            attitude: [roll, pitch, yaw],
            orientation: {
                let q = frame.rotation;
                [q.w, q.x, q.y, q.z]
            },
            velocity: array(self.velocity_at(0, axle)),
            angular_velocity: array(self.velocities[0].1),
            wheels,
            suspension: self.suspension.map(|h| self.joint(h).0),
            bumper: self.joint(self.bumper).0,
            bumper_contact,
            touching,
            lds_cap: self.lds_cap.map(|h| self.joint(h).0),
            swivel: self.joint(self.swivel).0,
            caster_load,
        }
    }
}
