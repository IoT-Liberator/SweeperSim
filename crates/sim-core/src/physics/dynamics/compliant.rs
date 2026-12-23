// SPDX-License-Identifier: Apache-2.0
//! Contacts with a yielding skin. Rapier still solves every joint, motor,
//! rigid stop and frame contact. Skin reactions are external link loads
//! for one step. See docs/soft.md for the reduced material model.
use super::*;
use crate::physics::soft::{Body, Material, Spec};

struct Hit {
    link: usize,
    at: Vector,
    normal: Vector,
    site: Vector,
    depth: f64,
    shell: Option<(f64, f64)>,
    bed: bool,
}

pub(super) struct Reaction {
    pub shell: Option<(f64, f64)>,
    pub depth: f64,
    link: usize,
    previous: Option<(Vector, Vector)>,
    #[cfg(test)]
    body: usize,
    #[cfg(test)]
    force: Vector,
    #[cfg(test)]
    point: Vector,
    #[cfg(test)]
    at: Vector,
}

impl Dynamics {
    pub(crate) fn set_soft(&mut self, specs: &[Spec], map_to_world: Pose) {
        for old in std::mem::take(&mut self.furnishings) {
            self.remove_static(old.core);
        }
        self.soft_contacts.clear();
        for spec in specs {
            let mut s = spec.clone();
            s.pose = map_to_world * s.pose;
            let mut body = Body::new(s);
            body.core = self.colliders.insert(
                ColliderBuilder::new(spec.core.clone())
                    .position(body.skin.pose * Pose::from_translation(spec.offset))
                    .friction(0.35) // Unmeasured core contact friction.
                    .friction_combine_rule(CoefficientCombineRule::Min)
                    .collision_groups(SCENE)
                    .user_data(OBSTACLE)
                    .build(),
            );
            self.furnishings.push(body);
        }
    }

    fn impressions(&self, body: &Body) -> Vec<Hit> {
        use rapier3d_f64::parry::query::details::contact_support_map_support_map;
        let mut hits = Vec::new();
        let pose = &body.skin.pose;
        let bounds = Cuboid::new(body.spec.half).compute_aabb(pose);
        for (link, parts) in self.parts.iter().enumerate() {
            for &handle in parts {
                let c = &self.colliders[handle];
                let part = *self.bodies[self.links[link]].position() * *c.position_wrt_parent().unwrap();
                if !bounds.intersects(&c.shape().compute_aabb(&part)) {
                    continue;
                }
                let Some(shape) = c.shape().as_support_map() else {
                    continue;
                };
                let Some(hit) = contact_support_map_support_map(&pose.inv_mul(&part), &body.spec, shape, 0.) else {
                    continue;
                };
                if hit.dist >= 0. || !self.hooks.coverage.keeps(handle, hit.point2) {
                    continue;
                }
                let shell = (handle == self.hooks.coverage.front).then(|| {
                    let p = self.hooks.coverage.turn * hit.point2;
                    (p.y.atan2(p.x), p.y)
                });
                hits.push(Hit {
                    link,
                    shell,
                    at: part * hit.point2,
                    site: hit.point1,
                    bed: false,
                    depth: -hit.dist,
                    normal: pose.rotation * hit.normal1,
                });
                if let Material::Sack { cut, .. } = body.spec.material {
                    // A second load path in parallel with the folding rim:
                    // compact the floor-bearing bed radially. Only count
                    // actual contacts inside the sack, within its foot.
                    let r = body.spec.footprint();
                    if r <= 0. {
                        continue;
                    }
                    let height = (body.spec.half.z - cut) * 0.5;
                    let bed = Cylinder::new(height, r);
                    let axis =
                        *pose * Pose::from_parts(Vector::Z * (cut + height), Rotation::from_rotation_x(FRAC_PI_2));
                    let Some(b) = contact_support_map_support_map(&axis.inv_mul(&part), &bed, shape, 0.) else {
                        continue;
                    };
                    if b.dist >= 0. || !self.hooks.coverage.keeps(handle, b.point2) {
                        continue;
                    }
                    let normal = axis.rotation * b.normal1;
                    // Unmeasured cutoff separating radial compaction from folding.
                    if normal.z.abs() < 0.5 {
                        let shell = (handle == self.hooks.coverage.front).then(|| {
                            let p = self.hooks.coverage.turn * b.point2;
                            (p.y.atan2(p.x), p.y)
                        });
                        hits.push(Hit {
                            link,
                            shell,
                            at: part * b.point2,
                            site: pose.inverse_transform_point(axis * b.point1),
                            bed: true,
                            depth: -b.dist,
                            normal,
                        });
                    }
                }
            }
        }
        hits
    }

    pub(super) fn press_soft(&mut self) {
        self.soft_contacts.clear();
        // Divide each link's damping budget among all its simultaneous
        // contact points, including the bed and any other furnishing.
        let patches: Vec<_> = self.furnishings.iter().map(|b| self.impressions(b)).collect();
        let mut per_link = vec![0usize; self.links.len()];
        for h in patches.iter().flatten() {
            per_link[h.link] += 1;
        }
        for (index, hits) in patches.into_iter().enumerate() {
            let body = &mut self.furnishings[index];
            body.relax();
            #[cfg(test)]
            {
                body.stats = crate::physics::soft::Stats {
                    work: body.stats.work,
                    ..Default::default()
                };
            }
            let mut reaction = Vector::ZERO;
            for h in &hits {
                // Overlapping link projections (e.g. the chassis just
                // inside the bumper) share a single disc's force, weighted
                // towards the deeper impression. Distinct patches add.
                // Unmeasured patch radius and depth scale, in metres.
                // Shift by the deepest neighbour before exponentiating:
                // even widely separated depths cannot produce 0 * infinity.
                let neighbours = hits.iter().filter(|g| g.bed == h.bed).filter_map(|g| {
                    let r2 = h.site.distance_squared(g.site) / 0.1_f64.powi(2);
                    (r2 < 1.).then_some((g.depth, (1. - r2).powi(2)))
                });
                let deepest = neighbours.clone().map(|(d, _)| d).fold(h.depth, f64::max);
                let weight = |d: f64| ((d - deepest) / 0.003).exp();
                let share = weight(h.depth) / neighbours.map(|(d, w)| w * weight(d)).sum::<f64>();
                let set = if h.bed {
                    0.
                } else {
                    body.press(h.site, body.skin.pose.rotation.inverse() * h.normal, h.depth)
                };
                let rb = &mut self.bodies[self.links[h.link]];
                let (v, omega) = self.velocities[h.link];
                let relative = v + omega.cross(h.at - rb.translation()) - body.velocity;
                let closing = -relative.dot(h.normal);
                let (spring, _elastic) = if h.bed {
                    let x = h.depth / body.spec.sink;
                    (GRAVITY * x * x, GRAVITY * h.depth * x * x / 3.)
                } else {
                    body.spec.elastic(h.depth, set, h.normal.z)
                };
                // A side hit can have very different moment arms for
                // compression and slip. Split both budgets over the same
                // witnesses, including the sack's horizontal mobility.
                let inverse_mass = |axis: Vector| {
                    let arm = (h.at - rb.translation()).cross(axis);
                    let inverse = rb.mass().recip() + arm.dot(rb.mass_properties().effective_world_inv_inertia * arm);
                    let bulk = match body.spec.material {
                        Material::Sack { mass, .. } => axis.with_z(0.).length_squared() / mass,
                        Material::Foam { .. } => 0.,
                    };
                    per_link[h.link] as f64 * inverse + hits.len() as f64 * bulk
                };
                let load = body.spec.damped(spring * share, closing, inverse_mass(h.normal));
                if load <= 0. {
                    continue;
                }
                let tangent = relative + closing * h.normal;
                // Keep the unmeasured 0.02 m/s regularisation unless the
                // Coulomb gain would exceed 1 / (DT * inverse_mass).
                let stop_speed = body.spec.friction * load * DT * inverse_mass(tangent.normalize_or_zero());
                let scale = (tangent.length() + 0.02).max(stop_speed);
                let force = (h.normal - body.spec.friction * tangent / scale) * load;
                let previous =
                    (!self.soft_contacts.iter().any(|c| c.link == h.link)).then(|| (rb.user_force(), rb.user_torque()));
                rb.add_force_at_point(force, h.at, true);
                reaction -= force;
                self.soft_contacts.push(Reaction {
                    shell: h.shell,
                    previous,
                    depth: h.depth,
                    link: h.link,
                    #[cfg(test)]
                    body: index,
                    #[cfg(test)]
                    force,
                    #[cfg(test)]
                    point: rb.position().inverse_transform_point(h.at),
                    #[cfg(test)]
                    at: h.at,
                });
                #[cfg(test)]
                {
                    body.stats.load += load;
                    body.stats.compression = body.stats.compression.max(h.depth.min(body.spec.limit()));
                    body.stats.energy += _elastic * share;
                    if h.shell.is_some() {
                        body.stats.bumper += load;
                    }
                    if self.lds_cap.is_some_and(|handle| {
                        let (tree, id) = self.multibody_joints.get(handle).unwrap();
                        tree.link(id).unwrap().rigid_body_handle() == self.links[h.link]
                    }) {
                        body.stats.cap += load;
                    }
                }
            }
            if let Material::Sack { mass, pull, .. } = body.spec.material {
                let free = body.velocity + reaction.with_z(0.) * (DT / mass);
                let friction = pull * (1. - reaction.z / (mass * GRAVITY)).max(0.);
                body.velocity = free.normalize_or_zero() * (free.length() - friction * DT / mass).max(0.);
                self.slide(index);
            }
        }
    }

    // Sweep the entire sack, including its overhang, against the static
    // scene and the other furnishings. Inelastic arrest at the first hit.
    fn slide(&mut self, index: usize) {
        let body = &self.furnishings[index];
        if body.velocity == Vector::ZERO {
            return;
        }
        let mut dt = DT;
        let mut limit = |pose: &Pose, shape: &dyn Geometry| {
            let options = ShapeCastOptions {
                max_time_of_impact: dt,
                stop_at_penetration: false,
                ..Default::default()
            };
            if let Ok(Some(hit)) = query::cast_shapes(
                &body.skin.pose,
                body.velocity,
                &*body.envelope,
                pose,
                Vector::ZERO,
                shape,
                options,
            ) {
                dt = dt.min(hit.time_of_impact);
            }
        };
        for &handle in &self.obstacles {
            let c = &self.colliders[handle];
            limit(c.position(), c.shape());
        }
        for (i, other) in self.furnishings.iter().enumerate() {
            if i != index {
                limit(&other.skin.pose, &*other.envelope);
            }
        }
        let body = &mut self.furnishings[index];
        let delta = body.velocity * dt;
        body.skin.pose.translation += delta;
        let core = &mut self.colliders[body.core];
        core.set_translation(core.translation() + delta);
        if dt < DT {
            body.velocity = Vector::ZERO;
        }
    }

    pub(super) fn finish_soft(&mut self) {
        for body in &mut self.furnishings {
            let bounds = Cuboid::new(body.spec.half).compute_aabb(&body.skin.pose);
            for &h in self.parts.iter().flatten() {
                let c = &self.colliders[h];
                if bounds.intersects(&c.compute_aabb()) {
                    body.drape(c.shape(), c.position(), |p| self.hooks.coverage.keeps(h, p));
                }
            }
        }
        for c in &self.soft_contacts {
            let rb = &mut self.bodies[self.links[c.link]];
            #[cfg(test)]
            {
                self.furnishings[c.body].stats.work -= c.force.dot(*rb.position() * c.point - c.at);
            }
            if let Some((force, torque)) = c.previous {
                rb.reset_forces(false);
                rb.reset_torques(false);
                rb.add_force(force, false);
                rb.add_torque(torque, false);
            }
        }
    }

    #[cfg(test)]
    pub(crate) fn soft_stats(&self, i: usize) -> crate::physics::soft::Stats {
        self.furnishings[i].measured()
    }

    #[cfg(test)]
    pub(crate) fn soft_triangles(&self, i: usize) -> Vec<[[f64; 3]; 3]> {
        self.furnishings[i].skin.triangles().map(|t| t.map(array)).collect()
    }

    #[cfg(test)]
    pub(crate) fn relax_soft(&mut self) {
        for i in 0..self.furnishings.len() {
            let b = &mut self.furnishings[i];
            b.stats = crate::physics::soft::Stats {
                work: b.stats.work,
                ..Default::default()
            };
            b.relax();
            if let Material::Sack { mass, pull, .. } = b.spec.material {
                b.velocity = b.velocity.normalize_or_zero() * (b.velocity.length() - pull * DT / mass).max(0.);
                self.slide(i);
            }
        }
    }
}
