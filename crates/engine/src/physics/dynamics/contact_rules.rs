// SPDX-License-Identifier: Apache-2.0
//! How the solver is told to treat contacts: tread coverage, floor regions,
//! fresh manifolds.

use super::*;

/// A contact manifold of a robot part. See [`Dynamics::manifolds`].
pub(super) struct Manifold {
    pub(super) other: ColliderHandle,
    pub(super) normal: Vector,
    pub(super) points: Vec<(Vector, f64, f64)>,
}

/// The bumper shell's circle, split at the ends of its front arc. The model
/// gives the shell as a full cylinder of the robot's radius on the bumper
/// link, its rear coinciding with the rigid body. Only the front arc,
/// `sim:angular_coverage_rad` wide, moves with the bumper: the solver sees
/// the shell's contacts there, and those of a copy of the shell fixed on
/// the chassis everywhere else, so a wall behind the robot neither drags
/// the shell along its joint nor reads as a bumper contact, and the
/// outline stays a full circle.
#[derive(Clone, Copy)]
pub(super) struct Coverage {
    /// The shell on the bumper link and its copy on the chassis, which is
    /// absent when the front arc is the whole circle.
    pub(super) front: ColliderHandle,
    pub(super) rear: ColliderHandle,
    /// Half the width of the front arc, rad.
    pub(super) half: f64,
    /// Rotation from the shell's collider frame to the bumper link's
    /// frame, in which bearings count from +X towards +Y.
    pub(super) turn: Rotation,
}

impl Coverage {
    /// Bearing about the shell's axis of a point in a shell collider's
    /// frame.
    pub(super) fn bearing(&self, local: Vector) -> f64 {
        let p = self.turn * local;
        p.y.atan2(p.x)
    }

    /// Whether the solver sees a contact at this point, given in the frame
    /// of the robot collider it lies on.
    pub(super) fn keeps(&self, collider: ColliderHandle, local: Vector) -> bool {
        if collider == self.front {
            self.bearing(local).abs() <= self.half
        } else if collider == self.rear {
            self.bearing(local).abs() >= self.half - SEAM
        } else {
            true
        }
    }
}

/// A contact of the chassis or shell farther off than this cannot close
/// within a step, which would take 2 m/s, m.
const OUT_OF_REACH: f64 = 0.005;

/// The solver's view of the robot's contacts: the shell's two arcs (see
/// [`Coverage`]), and the rolling parts' treads and shoulders (see
/// `Dynamics::new`). A floor box whose top reaches past a shoulder on every
/// side has no edge for the shoulder to rest on, and the shoulder stays
/// clear of its flat top while the robot rolls less than about 1.5° (a
/// tyre's) or 5.6° (the S50's roller's); the pair is skipped, saving a
/// cylinder's contact manifold per rolling part and step on the default
/// floor and away from edges. A tread keeps only the contacts on its rim
/// (see [`SIDE`]). With a relief, also the support contacts on the floor
/// (see [`Hooks::relieve`]); with floor regions, the friction of the
/// rolling parts on them (see [`Hooks::grip`]).
pub(super) struct Hooks {
    pub(super) coverage: Coverage,
    /// Every rolling part's tread and shoulders.
    pub(super) treads: Vec<ColliderHandle>,
    pub(super) shoulders: Vec<ColliderHandle>,
    /// Distance from a shoulder's centre beyond which no part of it lies,
    /// with a margin for a step's motion and the contact prediction, m.
    pub(super) reach: f64,
    /// The scene's floor relief, and how far `step` has moved a mesh floor
    /// up (down when negative) to the relief's upper bound near the robot.
    pub(super) surface: Option<std::sync::Arc<crate::scene::floor_relief::Surface>>,
    pub(super) shift: f64,
    /// The mesh floor's triangles with a surface of their own, if any (see
    /// [`Dynamics::set_floor_regions`]).
    pub(super) regions: Option<FloorRegions>,
}

/// Floor triangles with a surface of their own: the mesh's floor collider
/// and, by triangle index, the friction coefficient of the surface each
/// takes.
pub(super) struct FloorRegions {
    pub(super) floor: ColliderHandle,
    pub(super) friction: std::collections::HashMap<u32, f64>,
}

impl Hooks {
    /// A rolling part (tread or shoulder) on a floor triangle of a region
    /// takes the region's coefficient in place of the floor collider's,
    /// combined with its own by the colliders' rule, the one Rapier applies
    /// to every pair (Min here). Rapier holds friction per contact manifold,
    /// and a manifold with a triangle mesh is one triangle's. Every other
    /// pair, and every triangle outside the regions, keeps what the narrow
    /// phase computed.
    pub(super) fn grip(&self, context: &mut ContactModificationContext) {
        let Some(regions) = &self.regions else { return };
        let (floor_first, part) = if context.collider1 == regions.floor {
            (true, context.collider2)
        } else if context.collider2 == regions.floor {
            (false, context.collider1)
        } else {
            return;
        };
        if !(self.treads.contains(&part) || self.shoulders.contains(&part)) {
            return;
        }
        let (floor, part) = (&context.colliders[regions.floor], &context.colliders[part]);
        let (rules, mu) = (
            (floor.friction_combine_rule(), part.friction_combine_rule()),
            part.friction(),
        );
        let Some(rigid) = context.rigid_mut() else {
            return;
        };
        let triangle = if floor_first {
            rigid.manifold.subshape1
        } else {
            rigid.manifold.subshape2
        };
        if let Some(&own) = regions.friction.get(&triangle) {
            *rigid.friction = CoefficientCombineRule::combine(own, mu, rules.0, rules.1);
        }
    }

    /// The floor colliders that carry the relief have the contact
    /// modification hook: the grid's floor boxes whose top is at z = 0, or a
    /// mesh's floor layer. `step` lifts or lowers them to the relief's
    /// upper bound within reach of the robot, so that the narrow phase
    /// finds every contact the relief can make; here each support contact
    /// on such a floor (normal within about 2.6° of vertical) is moved to
    /// the relief's height at its point, and the manifold's normal is
    /// turned by the relief's grade at its first point. On a box the height
    /// is the relief's own; on a mesh it is the mesh's height there plus
    /// the relief. Risers, walls and every other face keep their contacts.
    pub(super) fn relieve(&self, context: &mut ContactModificationContext) {
        let Some(surface) = &self.surface else { return };
        let first = context.rigid_body1.is_none();
        let floor = if first {
            context.collider1
        } else {
            context.collider2
        };
        let block = &context.colliders[floor];
        if block.parent().is_some()
            || !block
                .active_hooks()
                .contains(ActiveHooks::MODIFY_SOLVER_CONTACTS)
        {
            return;
        }
        let boxed = block.shape().as_cuboid().is_some();
        let sign = if first { 1.0 } else { -1.0 };
        let shift = self.shift;
        let Some(rigid) = context.rigid_mut() else {
            return;
        };
        let up = *rigid.normal * sign;
        if up.z <= crate::scene::floor_relief::LEVEL {
            return;
        }
        // The mesh face's own grade, added to the relief's.
        let base = if boxed {
            [0.0; 2]
        } else {
            [-up.x / up.z, -up.y / up.z]
        };
        for (i, sc) in rigid.solver_contacts.iter_mut().enumerate() {
            let p = if first {
                &mut sc.anchor1
            } else {
                &mut sc.anchor2
            };
            let [z, dx, dy] = surface.profile(p.x, p.y);
            p.z = if boxed { z } else { p.z - shift + z };
            if i == 0 {
                *rigid.normal =
                    Vector::new(-(base[0] + dx), -(base[1] + dy), 1.0).normalize() * sign;
            }
            sc.dist = (sc.anchor2 - sc.anchor1).dot(*rigid.normal);
        }
    }
}

impl PhysicsHooks for Hooks {
    fn filter_contact_pair(&self, context: &PairFilterContext) -> Option<SolverFlags> {
        let (c1, c2) = (context.collider1, context.collider2);
        let (shoulder, other) = if self.shoulders.contains(&c1) {
            (c1, c2)
        } else if self.shoulders.contains(&c2) {
            (c2, c1)
        } else {
            return Some(SolverFlags::COMPUTE_RIGID_IMPULSES);
        };
        let floor = &context.colliders[other];
        let flat = floor.user_data != OBSTACLE
            && floor.parent().is_none()
            && floor.shape().as_cuboid().is_some_and(|cuboid| {
                let at = floor
                    .position()
                    .inverse_transform_point(context.colliders[shoulder].position().translation);
                let half = cuboid.half_extents;
                at.z > 0.0 && at.x.abs() + self.reach < half.x && at.y.abs() + self.reach < half.y
            });
        (!flat).then_some(SolverFlags::COMPUTE_RIGID_IMPULSES)
    }

    fn modify_solver_contacts(&self, context: &mut ContactModificationContext) {
        self.relieve(context);
        self.grip(context);
        let tread = [context.collider1, context.collider2]
            .into_iter()
            .find(|c| self.treads.contains(c));
        if let Some(tread) = tread {
            // Parry cylinders run along Y.
            let axis = context.colliders[tread].position().rotation * Vector::Y;
            if let Some(rigid) = context.rigid_mut() {
                if rigid.normal.dot(axis).abs() > SIDE {
                    rigid.solver_contacts.clear();
                }
            }
            return;
        }
        let coverage = &self.coverage;
        let first = context.collider1 == coverage.front || context.collider1 == coverage.rear;
        let collider = if first {
            context.collider1
        } else {
            context.collider2
        };
        let mesh = [context.collider1, context.collider2]
            .iter()
            .any(|&c| context.colliders[c].shape().as_trimesh().is_some());
        let Some(rigid) = context.rigid_mut() else {
            return;
        };
        let manifold = rigid.manifold;
        rigid.solver_contacts.retain(|contact| {
            // The low 31 bits index the manifold point.
            let point = &manifold.points[(contact.contact_id[0] & 0x7fff_ffff) as usize];
            coverage.keeps(
                collider,
                if first {
                    point.local_p1
                } else {
                    point.local_p2
                },
            )
        });
        // The chassis and shell ride some 10 mm over the floor, inside the
        // contact prediction distance, so every triangle of a mesh floor
        // under them becomes a constraint that never pushes. On a finely cut
        // floor they were most of the solver's work. A mesh manifold that is
        // all far off and carries no impulse is left out. Boxes are few and
        // keep theirs: leaving any out reorders the solver's passes.
        let idle = mesh
            && rigid.solver_contacts.iter().all(|contact| {
                let point = &manifold.points[(contact.contact_id[0] & 0x7fff_ffff) as usize];
                contact.dist > OUT_OF_REACH && point.data.impulse == 0.0
            });
        if idle {
            rigid.solver_contacts.clear();
        }
    }
}

/// Parry keeps a contact between two convex shapes for the next step while
/// they have turned less than a degree, with its points fixed to the shapes.
/// On a turning wheel a kept point travels round with the tread, so the
/// floor's push acts off the axle and turns the wheel on (by about 1 % of
/// its speed at 5 rad/s), and when the wheel is the pair's first shape the
/// kept normal tilts with it and pushes the robot along. So this dispatcher
/// has every contact computed afresh at every step; the old points remain
/// only to carry their impulses over.
///
/// Beside the edge of a box it computes the contact with only the piece of the
/// box near the part (see [`beside_an_edge`]).
///
/// Everything else falls through to the default dispatcher.
pub(super) struct RobotContacts;

/// [`beside_an_edge`] keeps a box for one to two of these past a part, m. The
/// piece ends on multiples of it: one that moved with each rounding of the
/// part's pose would keep a robot at rest across an edge trembling.
const KEPT: f64 = 0.25;

/// The piece of a box around a part beside one of its edges, and the piece's
/// centre in the box's frame; nothing when the whole box serves. `part` is
/// the part's bounds in the box's frame.
///
/// Parry finds a cylinder's contact by iterating to fixed tolerances of some
/// 1e-15 m, which rounding already exceeds for coordinates of ten metres.
/// Beside an edge of the open floor's boxes, hundreds of metres long, about
/// one contact in several thousand came out centimetres deep where the part
/// only touched the box or was clear of it, and the solver threw the robot
/// into the air. What lies farther off cannot change the contact, so a piece
/// about the size of the part gives the same one without the rounding. A part
/// that reaches past the box on one axis only lies on a face, and the whole
/// box serves there.
fn beside_an_edge(half: Vector, part: &Aabb, prediction: Real) -> Option<(Cuboid, Vector)> {
    let (half, mins, maxs) = (half.to_array(), part.mins.to_array(), part.maxs.to_array());
    let reaches_out =
        |&i: &usize| mins[i] - prediction < -half[i] || maxs[i] + prediction > half[i];
    if (0..3).filter(reaches_out).count() < 2 {
        return None;
    }
    let low: [f64; 3] =
        std::array::from_fn(|i| (((mins[i] / KEPT).floor() - 1.0) * KEPT).clamp(-half[i], half[i]));
    let high: [f64; 3] =
        std::array::from_fn(|i| (((maxs[i] / KEPT).ceil() + 1.0) * KEPT).clamp(-half[i], half[i]));
    let (low, high) = (Vector::from(low), Vector::from(high));
    Some((Cuboid::new((high - low) / 2.0), (low + high) / 2.0))
}

impl QueryDispatcher for RobotContacts {
    fn intersection_test(
        &self,
        _: &Pose,
        _: &dyn Geometry,
        _: &dyn Geometry,
    ) -> Result<ShapeIntersection, Unsupported> {
        Err(Unsupported)
    }

    fn distance(
        &self,
        _: &Pose,
        _: &dyn Geometry,
        _: &dyn Geometry,
    ) -> Result<ShapeDistance, Unsupported> {
        Err(Unsupported)
    }

    fn contact(
        &self,
        _: &Pose,
        _: &dyn Geometry,
        _: &dyn Geometry,
        _: Real,
    ) -> Result<Option<query::Contact>, Unsupported> {
        Err(Unsupported)
    }

    fn closest_points(
        &self,
        _: &Pose,
        _: &dyn Geometry,
        _: &dyn Geometry,
        _: Real,
    ) -> Result<ClosestPoints, Unsupported> {
        Err(Unsupported)
    }

    fn cast_shapes(
        &self,
        _: &Pose,
        _: Vector,
        _: &dyn Geometry,
        _: &dyn Geometry,
        _: ShapeCastOptions,
    ) -> Result<Option<ShapeCastHit>, Unsupported> {
        Err(Unsupported)
    }

    fn cast_shapes_nonlinear(
        &self,
        _: &NonlinearRigidMotion,
        _: &dyn Geometry,
        _: &NonlinearRigidMotion,
        _: &dyn Geometry,
        _: Real,
        _: Real,
        _: bool,
    ) -> Result<Option<ShapeCastHit>, Unsupported> {
        Err(Unsupported)
    }
}

impl PersistentQueryDispatcher<ContactManifoldData, ContactData> for RobotContacts {
    fn contact_manifolds(
        &self,
        pos12: &Pose,
        g1: &dyn Geometry,
        g2: &dyn Geometry,
        prediction: Real,
        manifolds: &mut Vec<query::ContactManifold<ContactManifoldData, ContactData>>,
        workspace: &mut Option<ContactManifoldsWorkspace>,
    ) -> Result<(), Unsupported> {
        for manifold in manifolds.iter_mut() {
            manifold.mark_shapes_deformed();
        }
        let (box_first, whole, part) = match (g1.as_cuboid(), g2.as_cuboid()) {
            (Some(whole), None) => (true, whole, g2.compute_aabb(pos12)),
            (None, Some(whole)) => (false, whole, g1.compute_aabb(&pos12.inverse())),
            _ => return Err(Unsupported),
        };
        let (piece, centre) =
            beside_an_edge(whole.half_extents, &part, prediction).ok_or(Unsupported)?;
        let (g1, g2, pos12): (&dyn Geometry, &dyn Geometry, _) = if box_first {
            (&piece, g2, Pose::from_translation(-centre) * *pos12)
        } else {
            (g1, &piece, *pos12 * Pose::from_translation(centre))
        };
        DefaultQueryDispatcher
            .contact_manifolds(&pos12, g1, g2, prediction, manifolds, workspace)?;
        for point in manifolds
            .iter_mut()
            .flat_map(|manifold| &mut manifold.points)
        {
            *(if box_first {
                &mut point.local_p1
            } else {
                &mut point.local_p2
            }) += centre;
        }
        Ok(())
    }

    fn contact_manifold_convex_convex(
        &self,
        _: &Pose,
        _: &dyn Geometry,
        _: &dyn Geometry,
        _: Option<&dyn NormalConstraints>,
        _: Option<&dyn NormalConstraints>,
        _: Real,
        manifold: &mut query::ContactManifold<ContactManifoldData, ContactData>,
    ) -> Result<(), Unsupported> {
        manifold.mark_shapes_deformed();
        Err(Unsupported)
    }
}
