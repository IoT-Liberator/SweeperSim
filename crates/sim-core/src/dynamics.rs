// SPDX-License-Identifier: Apache-2.0
//! Rigid-body dynamics of one robot on a static scene, in 3D, with Rapier.
//!
//! The robot is one multibody in reduced coordinates, built from its
//! [`Model`]: the chassis is the free-floating root and every joint of the
//! model is an exact joint of the tree, so the 5 g castor parts cannot drift
//! away from the 3 kg chassis. Joint springs and viscous joint damping are
//! integrated implicitly in the multibody dynamics; joint limits, the drive
//! motors, gear friction and the contacts are velocity constraints of the
//! same solve (four substeps per step).
//!
//! Frames: the model frame is the shell centre at floor level, +X forward,
//! +Y left, +Z up. The world starts with the model frame on its origin, the
//! floor top at z = 0 and gravity along -Z.
//!
//! [`Dynamics::step`] advances 1/400 s with the bridge duties held. A drive
//! motor gives `duty × effort − damping × speed` at the wheel, the model
//! file's linear law, in all four quadrants: braking a wheel that turns
//! against the duty takes up to twice the stall torque `effort` at the
//! no-load speed. It is a force-based joint motor that the solver treats
//! implicitly. A current limit of the motor driver, if the real robot has
//! one, would be a separate parameter of the model. The gearbox adds dry
//! friction up to the joint's `friction` torque as a bounded constraint
//! that drives the joint speed towards zero: it holds a wheel at rest, and
//! since it can only remove relative motion it never adds energy.
//!
//! The MCU path uses [`Dynamics::step_powered`] on equipped robots. Its
//! torque line comes from the winding resistance, torque constant, back
//! EMF and loaded supply, with the same friction and contact solver.

use super::robot::{JointKind, Model, Shape};
use rapier3d_f64::glamx::EulerRot;
use rapier3d_f64::parry::query::details::NormalConstraints;
use rapier3d_f64::parry::query::{
    self, ClosestPoints, ContactManifoldsWorkspace, DefaultQueryDispatcher, NonlinearRigidMotion,
    PersistentQueryDispatcher, QueryDispatcher, ShapeCastHit, ShapeCastOptions, ShapeDistance,
    ShapeIntersection, Unsupported,
};
use rapier3d_f64::parry::shape::Shape as Geometry;
use rapier3d_f64::prelude::*;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

pub const RATE: f64 = 400.0;
pub const DT: f64 = 1.0 / RATE;
const GRAVITY: f64 = 9.80665;
/// Speed of a tyre's loaded contact over the floor above which the tyre
/// counts as slipping, m/s.
const SLIP: f64 = 0.005;
/// Least vertical component of a contact normal for the contact to
/// support the robot: within about 45° of the vertical. A riser or a wall
/// beside a wheel pushes sideways and carries none of the floor load.
const SUPPORT: f64 = 0.7;
/// Width of the contact tread of a wheel or roller, m. See `new`.
const TREAD: f64 = 0.00002;
/// Radial clearance of a wheel's or roller's shoulders inside its tread, m.
/// See `new`.
const SHOULDER: f64 = 0.0005;
/// Largest |cos| of the angle between a tread contact's normal and the
/// part's axis that the solver keeps: a contact whose normal leans more
/// than 30° towards the axis lies on the tread's flat side. See `new`.
const SIDE: f64 = 0.5;
/// Travel over which a spring preloaded against a stop takes up its
/// preload, m. See `step`.
const PRELOAD_RAMP: f64 = 0.00002;
/// Natural frequency of the joint end stops, Hz. Rapier solves a stop as a
/// soft constraint whose relaxation leaves a joint held against it with a
/// small velocity, proportional to the load and falling with the stiffness;
/// a wheel hanging on its stop starts to chatter from about 5 kHz at this
/// step and substep count. At 2 kHz the 0.18 kg bumper shell sees a stop of
/// about 28 MN/m. `step` moves a stop in ahead of a joint running into it.
const STOP_FREQUENCY: f64 = 2000.0;

/// Overlap of the shell's front arc and the chassis' rear arc at their
/// seams on the sides, rad. A side contact right on the seam is held by
/// the chassis whichever side rounding puts it on. See [`Coverage`].
const SEAM: f64 = 0.02;

/// Collision groups: robot parts meet the scene, never each other.
const ROBOT: InteractionGroups = InteractionGroups::new(
    Group::GROUP_1,
    Group::GROUP_1.complement(),
    InteractionTestMode::And,
);
const SCENE: InteractionGroups =
    InteractionGroups::new(Group::GROUP_2, Group::ALL, InteractionTestMode::And);
/// Collider user data of a scene box that stands on the floor: a wall or
/// the invisible boundary of unknown space. Floor boxes carry zero.
const OBSTACLE: u128 = 1;
/// The default floor: an infinite plane for any robot speed, its top at
/// z = 0.
pub(crate) const DEFAULT_FLOOR: Block = Block {
    center: [0.0, 0.0, -0.5],
    half: [500.0, 500.0, 0.5],
    yaw: 0.0,
    friction: 0.0,
};

/// A static box of the scene in the world frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Block {
    pub center: [f64; 3],
    /// Half extents along the box's own axes, m.
    pub half: [f64; 3],
    /// Rotation of the box about +Z through its centre, rad.
    pub yaw: f64,
    /// Coulomb coefficient; robot surfaces combine with it by taking the
    /// smaller of the two.
    pub friction: f64,
}

impl Block {
    /// Shared by scene placement validation and the installed threshold.
    pub(crate) fn threshold_shape(&self, run: f64, high_right: bool) -> Option<SharedShape> {
        let [x, y, z] = self.half;
        let mut points = Vec::with_capacity(8);
        for end in [-x, x] {
            for sign in [-1.0, 1.0] {
                points.push(Vector::new(end, sign * y, -z));
                let inset = if high_right && sign < 0.0 { 0.0 } else { run };
                points.push(Vector::new(end, sign * (y - inset), z));
            }
        }
        SharedShape::convex_hull(&points)
    }
}

/// What one drive wheel is doing after a step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WheelState {
    /// Rotation relative to its hub since the start, counting whole turns,
    /// rad. Positive drives the robot forward.
    pub angle: f64,
    /// Angular speed relative to its hub, rad/s.
    pub speed: f64,
    /// The tyre slides over the floor where the floor carries it: at some
    /// loaded support contact the tyre's surface moves along the floor
    /// faster than 5 mm/s.
    pub slipping: bool,
    /// Normal force from the floor, N: the support contacts only, whose
    /// normal is within about 45° of the vertical.
    pub load: f64,
}

/// Ground truth after a step. Positions and velocities are in the world
/// frame unless stated otherwise.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct State {
    /// Midpoint of the drive axle at floor level (z = 0 in the model frame),
    /// m. The planar model's pose refers to this point.
    pub axle: [f64; 3],
    /// Model frame origin: the shell centre at floor level, m.
    pub origin: [f64; 3],
    /// Chassis roll, pitch and yaw (about the fixed X, Y and Z axes in that
    /// order), rad. Yaw counts whole turns. Yaw is the heading of the
    /// forward axis' horizontal projection, and is undefined when the
    /// chassis stands on its nose or tail (pitch ±90°), where it can jump
    /// by up to π; `orientation` has no such gap.
    pub attitude: [f64; 3],
    /// Chassis orientation, the model frame in the world, as a unit
    /// quaternion `[w, x, y, z]`: the same rotation as `attitude`.
    pub orientation: [f64; 4],
    /// Velocity of the axle reference point, m/s.
    pub velocity: [f64; 3],
    /// Angular velocity of the chassis, rad/s.
    pub angular_velocity: [f64; 3],
    /// Left, right.
    pub wheels: [WheelState; 2],
    /// Suspension displacement, left and right, m; positive retracts the
    /// wheel into the shell.
    pub suspension: [f64; 2],
    /// Bumper shell displacement, m; negative pushes it back.
    pub bumper: f64,
    /// While the front arc of the shell touches the scene: lateral position
    /// (body Y, m) of its deepest contact point within a switch's bearings,
    /// or 0, the centre, while it touches within both the left and the
    /// right switch's bearings at once.
    pub bumper_contact: Option<f64>,
    /// Some part of the robot touches a wall or the boundary of unknown
    /// space.
    pub touching: bool,
    /// LDS cap displacement, m; negative presses it down. Absent on robots
    /// without a cap.
    pub lds_cap: Option<f64>,
    /// Castor swivel angle about +Z, counting whole turns, rad. Zero has the
    /// roller trailing straight behind the swivel axis.
    pub swivel: f64,
    /// Normal force from the floor on the castor, N, counted as a wheel's
    /// load is.
    pub caster_load: f64,
}

/// One contact point of a robot part with the scene. See
/// [`Dynamics::contact_points`].
#[cfg(test)]
pub struct ContactPoint {
    pub link: usize,
    /// World frame.
    pub at: [f64; 3],
    /// Unit normal, world frame, from the scene towards the robot part.
    pub normal: [f64; 3],
    /// Normal force over the last step, N.
    pub force: f64,
    /// The scene part is a mesh's trim layer.
    pub trim: bool,
}

/// A contact manifold of a robot part. See [`Dynamics::manifolds`].
struct Manifold {
    other: ColliderHandle,
    normal: Vector,
    points: Vec<(Vector, f64, f64)>,
}

struct Wheel {
    joint: MultibodyJointHandle,
    /// Index of the wheel link, whose colliders are its tyre's: the tread
    /// and, when it rolls about the joint's axis, the shoulders.
    link: usize,
    /// Stall torque at full duty, N·m: the motor's torque at zero speed.
    stall: f64,
    /// Torque lost per unit of wheel speed, N·m·s/rad.
    damping: f64,
    friction: f64,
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
struct Coverage {
    /// The shell on the bumper link and its copy on the chassis, which is
    /// absent when the front arc is the whole circle.
    front: ColliderHandle,
    rear: ColliderHandle,
    /// Half the width of the front arc, rad.
    half: f64,
    /// Rotation from the shell's collider frame to the bumper link's
    /// frame, in which bearings count from +X towards +Y.
    turn: Rotation,
}

impl Coverage {
    /// Bearing about the shell's axis of a point in a shell collider's
    /// frame.
    fn bearing(&self, local: Vector) -> f64 {
        let p = self.turn * local;
        p.y.atan2(p.x)
    }

    /// Whether the solver sees a contact at this point, given in the frame
    /// of the robot collider it lies on.
    fn keeps(&self, collider: ColliderHandle, local: Vector) -> bool {
        if collider == self.front {
            self.bearing(local).abs() <= self.half
        } else if collider == self.rear {
            self.bearing(local).abs() >= self.half - SEAM
        } else {
            true
        }
    }
}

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
struct Hooks {
    coverage: Coverage,
    /// Every rolling part's tread and shoulders.
    treads: Vec<ColliderHandle>,
    shoulders: Vec<ColliderHandle>,
    /// Distance from a shoulder's centre beyond which no part of it lies,
    /// with a margin for a step's motion and the contact prediction, m.
    reach: f64,
    /// The scene's floor relief, and how far `step` has moved a mesh floor
    /// up (down when negative) to the relief's upper bound near the robot.
    surface: Option<std::sync::Arc<crate::surface::Surface>>,
    shift: f64,
    /// The mesh floor's triangles with a surface of their own, if any (see
    /// [`Dynamics::set_floor_regions`]).
    regions: Option<FloorRegions>,
}

/// Floor triangles with a surface of their own: the mesh's floor collider
/// and, by triangle index, the friction coefficient of the surface each
/// takes.
struct FloorRegions {
    floor: ColliderHandle,
    friction: std::collections::HashMap<u32, f64>,
}

impl Hooks {
    /// A rolling part (tread or shoulder) on a floor triangle of a region
    /// takes the region's coefficient in place of the floor collider's,
    /// combined with its own by the colliders' rule, the one Rapier applies
    /// to every pair (Min here). Rapier holds friction per contact manifold,
    /// and a manifold with a triangle mesh is one triangle's. Every other
    /// pair, and every triangle outside the regions, keeps what the narrow
    /// phase computed.
    fn grip(&self, context: &mut ContactModificationContext) {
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
        let (rules, mu) = ((floor.friction_combine_rule(), part.friction_combine_rule()), part.friction());
        let Some(rigid) = context.rigid_mut() else { return };
        let triangle = if floor_first { rigid.manifold.subshape1 } else { rigid.manifold.subshape2 };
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
    fn relieve(&self, context: &mut ContactModificationContext) {
        let Some(surface) = &self.surface else { return };
        let first = context.rigid_body1.is_none();
        let floor = if first { context.collider1 } else { context.collider2 };
        let block = &context.colliders[floor];
        if block.parent().is_some() || !block.active_hooks().contains(ActiveHooks::MODIFY_SOLVER_CONTACTS) {
            return;
        }
        let boxed = block.shape().as_cuboid().is_some();
        let sign = if first { 1.0 } else { -1.0 };
        let shift = self.shift;
        let Some(rigid) = context.rigid_mut() else { return };
        let up = *rigid.normal * sign;
        if up.z <= crate::surface::LEVEL {
            return;
        }
        // The mesh face's own grade, added to the relief's.
        let base = if boxed { [0.0; 2] } else { [-up.x / up.z, -up.y / up.z] };
        for (i, sc) in rigid.solver_contacts.iter_mut().enumerate() {
            let p = if first { &mut sc.anchor1 } else { &mut sc.anchor2 };
            let [z, dx, dy] = surface.profile(p.x, p.y);
            p.z = if boxed { z } else { p.z - shift + z };
            if i == 0 {
                *rigid.normal = Vector::new(-(base[0] + dx), -(base[1] + dy), 1.0).normalize() * sign;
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
        let tread = [context.collider1, context.collider2].into_iter().find(|c| self.treads.contains(c));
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
        let Some(rigid) = context.rigid_mut() else {
            return;
        };
        let manifold = rigid.manifold;
        rigid.solver_contacts.retain(|contact| {
            // The low 31 bits index the manifold point.
            let point = &manifold.points[(contact.contact_id[0] & 0x7fff_ffff) as usize];
            coverage.keeps(collider, if first { point.local_p1 } else { point.local_p2 })
        });
    }
}

/// A joint's end stops. See `step`.
struct Stop {
    joint: MultibodyJointHandle,
    axis: JointAxis,
    limits: [f64; 2],
}

/// A joint whose spring holds it against a stop at its model position, as
/// the bumper shell's spring holds it forward.
struct Preload {
    joint: MultibodyJointHandle,
    axis: usize,
    stiffness: f64,
    /// Spring reference, beyond the stop.
    reference: f64,
}

mod compliant;
#[cfg(test)]
mod soft_rig;

pub struct Dynamics {
    pub(crate) furnishings: Vec<crate::soft::Body>,
    soft_contacts: Vec<compliant::Reaction>,
    pipeline: PhysicsPipeline,
    params: IntegrationParameters,
    islands: IslandManager,
    broad_phase: DefaultBroadPhase,
    narrow_phase: NarrowPhase,
    bodies: RigidBodySet,
    colliders: ColliderSet,
    impulse_joints: ImpulseJointSet,
    multibody_joints: MultibodyJointSet,
    soft_bodies: SoftBodySet,
    ccd: CCDSolver,
    /// One body per model link, in model order; the first is the chassis.
    links: Vec<RigidBodyHandle>,
    /// Velocity of each link's centre of mass and its angular velocity,
    /// world frame, at the end of the last step. See [`Self::link_velocities`].
    velocities: Vec<(Vector, Vector)>,
    /// The model frame in the chassis body's frame.
    origin: Pose,
    /// Each link's colliders, in model order, with their poses in the
    /// link's frame.
    parts: Vec<Vec<ColliderHandle>>,
    part_frames: Vec<Vec<Pose>>,
    /// The floor boxes, and whether they are the default floor.
    floor: Vec<ColliderHandle>,
    default_floor: bool,
    /// Friction of the default floor.
    floor_friction: f64,
    /// Walls and other boxes standing on the floor.
    obstacles: Vec<ColliderHandle>,
    /// The obstacles that floor rays meet as well as the floor: a mesh's
    /// obstacle and trim layers, a relief's thresholds.
    ramps: Vec<ColliderHandle>,
    /// A mesh's floor layer carrying a relief, and its height in the world
    /// without the relief's shift.
    mesh_floor: Option<(ColliderHandle, f64)>,
    /// A mesh's trim layer, an obstacle told apart in contact reports.
    mesh_trim: Option<ColliderHandle>,
    /// Axle midpoint at floor level, model frame.
    axle: Vector,
    wheels: [Wheel; 2],
    wheel_motor: Option<super::robot::WheelMotor>,
    suspension: [MultibodyJointHandle; 2],
    bumper: MultibodyJointHandle,
    bumper_link: usize,
    hooks: Hooks,
    /// Bearings of the left and right bumper switches, rad.
    switches: [[f64; 2]; 2],
    lds_cap: Option<MultibodyJointHandle>,
    swivel: MultibodyJointHandle,
    roller: Option<MultibodyJointHandle>,
    /// The castor fork and the links below it.
    caster_links: Vec<usize>,
    stops: Vec<Stop>,
    preloads: Vec<Preload>,
    state: State,
    /// A motor winding open circuit: no torque and no current.
    open: [bool; 2],
    /// Force on the chassis from outside the world, N, world frame.
    push: Vector,
    /// Where a hand holds the chassis: the model frame's pose.
    held: Option<Pose>,
    /// Whether the chassis carries an external force from the last step.
    forced: bool,
}

/// Parry keeps a contact between two convex shapes for the next step while
/// they have turned less than a degree, with its points fixed to the shapes.
/// On a turning wheel a kept point travels round with the tread, so the
/// floor's push acts off the axle and turns the wheel on (by about 1 % of
/// its speed at 5 rad/s), and when the wheel is the pair's first shape the
/// kept normal tilts with it and pushes the robot along. This dispatcher
/// has every contact computed afresh at every step; the old points remain
/// only to carry their impulses over. Everything else falls through to the
/// default dispatcher.
struct FreshContacts;

impl QueryDispatcher for FreshContacts {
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

impl PersistentQueryDispatcher<ContactManifoldData, ContactData> for FreshContacts {
    fn contact_manifolds(
        &self,
        _: &Pose,
        _: &dyn Geometry,
        _: &dyn Geometry,
        _: Real,
        manifolds: &mut Vec<query::ContactManifold<ContactManifoldData, ContactData>>,
        _: &mut Option<ContactManifoldsWorkspace>,
    ) -> Result<(), Unsupported> {
        for manifold in manifolds {
            manifold.mark_shapes_deformed();
        }
        Err(Unsupported)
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

/// Rapier pose of a model pose `[x, y, z, roll, pitch, yaw]`.
fn pose([x, y, z, roll, pitch, yaw]: [f64; 6]) -> Pose {
    Pose::from_parts(
        Vector::new(x, y, z),
        Rotation::from_euler(EulerRot::ZYX, yaw, pitch, roll),
    )
}

fn array(v: Vector) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// The free coordinate of a joint whose frame has X along its axis.
fn free_axis(kind: JointKind) -> JointAxis {
    match kind {
        JointKind::Prismatic => JointAxis::LinX,
        _ => JointAxis::AngX,
    }
}

impl Dynamics {
    /// The robot at rest on an infinite flat floor, model frame on the world
    /// origin. `floor_friction` is the floor's Coulomb coefficient; robot
    /// surfaces combine with any scene surface by taking the smaller of the
    /// two coefficients.
    pub fn new(model: &Model, floor_friction: f64) -> Self {
        let mut params = IntegrationParameters::default();
        params.dt = DT;
        // Rolling contacts move over the tyre every step; recycled contact
        // points would stay fixed to the turning wheel.
        params.contact_recycling = false;
        params.contact_clustering = false;
        // The robot is slow and the scene static: no continuous detection.
        params.max_ccd_substeps = 0;
        // With one solver pass per substep, gear friction and contacts leave
        // a robot pressed against a wall with zero duty creeping at about
        // 1.4 µm/s; with two, at 0.02 µm/s, for some 3 % more time.
        params.num_internal_pgs_iterations = 2;

        let mut bodies = RigidBodySet::new();
        let mut colliders = ColliderSet::new();
        let mut links = Vec::new();
        let mut parts = Vec::new();
        let mut part_frames = Vec::new();
        let mut origin = Pose::IDENTITY;
        let (mut treads, mut all_shoulders) = (Vec::new(), Vec::new());
        // `Model::parse` checks the bumper joint and its shell.
        let bumper_link = model
            .joints
            .iter()
            .find(|j| j.name == "front_bumper_slide")
            .map(|j| j.child)
            .expect("checked by Model::parse");
        for (index, link) in model.links.iter().enumerate() {
            // Each body's frame is its link's frame moved to the centre of
            // mass: Rapier integrates a free multibody root as if its centre
            // of mass were at its frame origin, and with the chassis' centre
            // of mass ahead of the axle a turn on the spot would otherwise
            // walk the robot round a circle.
            let [x, y, z, ..] = link.inertial;
            let com = Pose::from_translation(Vector::new(x, y, z));
            let body = RigidBodyBuilder::dynamic()
                .pose(pose(link.pose) * com)
                .additional_mass_properties(MassProperties::with_principal_inertia_frame(
                    Vector::ZERO,
                    link.mass,
                    Vector::from(link.inertia),
                    pose(link.inertial).rotation,
                ))
                .can_sleep(false)
                .build();
            let handle = bodies.insert(body);
            links.push(handle);
            if index == 0 {
                origin = com.inverse();
            }
            // The axis the link turns about, when it is a wheel or roller.
            let spin = model
                .joints
                .iter()
                .find(|j| j.child == index && j.kind == JointKind::Revolute)
                .map(|j| Vector::from(j.axis));
            let mut attached = Vec::new();
            let mut frames = Vec::new();
            let mut shoulders = Vec::new();
            for collision in &link.collisions {
                let place = com.inverse() * pose(collision.pose);
                let (shape, rolls) = match collision.shape {
                    Shape::Cylinder { radius, length } => {
                        // Parry cylinders run along Y, SDF ones along Z.
                        let place =
                            place * Pose::from_rotation(Rotation::from_rotation_x(FRAC_PI_2));
                        let axis = (pose(link.pose) * place).rotation * Vector::Y;
                        // Rapier touches a flat tread to the floor at its two
                        // edges. Rigid Coulomb points a tread's width apart
                        // scrub whenever the wheel turns about the vertical,
                        // as both wheels and the castor roller do in a turn on
                        // the spot: the scrub costs turning torque, drags the
                        // castor off its line, and while the points slide the
                        // wheel loses the lateral hold that the sticking middle
                        // of a real tread keeps. The narrow tread is the usual
                        // point contact of a wheel; the part's width is kept
                        // by its shoulders, below. The tread's two edge points
                        // still rock a standing robot in a small sustained
                        // roll whose rate grows with their spacing: 1e-3 rad/s
                        // at half a millimetre, a gyroscope count and 13
                        // accelerometer counts at the IMU; 5e-5 rad/s at 20
                        // micrometres.
                        // (SDF files round their right angles to six decimals.)
                        let rolls = matches!(spin, Some(spin) if spin.cross(axis).length() < 1e-5);
                        if rolls {
                            shoulders.push((place, radius, length, collision.mu));
                        }
                        let width = if rolls { length.min(TREAD) } else { length };
                        (ColliderBuilder::cylinder(width / 2.0, radius).position(place), rolls)
                    }
                    Shape::Sphere { radius } => (ColliderBuilder::ball(radius).position(place), false),
                    Shape::Box { size: [x, y, z] } => {
                        (ColliderBuilder::cuboid(x / 2.0, y / 2.0, z / 2.0).position(place), false)
                    }
                };
                frames.push(com * shape.position);
                let hooks = if (index == bumper_link && collision.name == "shell") || rolls {
                    ActiveHooks::MODIFY_SOLVER_CONTACTS
                } else {
                    ActiveHooks::empty()
                };
                let collider = shape
                    .active_hooks(hooks)
                    .density(0.0)
                    .friction(collision.mu)
                    .friction_combine_rule(CoefficientCombineRule::Min)
                    .collision_groups(ROBOT)
                    .build();
                let collider = colliders.insert_with_parent(collider, handle, &mut bodies);
                if rolls {
                    treads.push(collider);
                }
                attached.push(collider);
            }
            // A rolling part's shoulders, tyre or roller alike: a cylinder
            // of its full width, SHOULDER smaller in radius than the tread,
            // after the model's collisions. On a flat floor it stays clear
            // (the loaded tread sinks some 0.2 mm in) and changes nothing; a
            // ledge beside the part's centre that the real part would rest
            // on, or both edges of a groove narrower than the part, catch
            // it, the part standing SHOULDER lower than on the floor. The
            // robot must roll by about 1.5° before a tyre's shoulder edge
            // meets a flat floor (1° on a mesh floor, where the S50's tread
            // sinks 0.31 mm), by about 5.6° for the S50's roller, whose
            // tread sinks some 10 µm under the castor's 5 N.
            //
            // The tread stands for the middle of the part's rim, so the
            // solver keeps only its rim contacts (`Hooks`, SIDE): its flat
            // sides lie inside the real part, whose own sides are the
            // shoulders'. An edge that the tread meets nearly along its
            // plane, a groove's or a riser's, would touch those sides and
            // push the part sideways with no lift: a castor roller of a
            // 20 µm tread alone fell into grooves of 1.5 to 5 mm at 80° to
            // 85° from their normal and the groove's walls steered the robot
            // along them; with shoulders but its sides kept, the tread stood
            // 0.5 mm into a 1.5 mm groove and its sides still steered the
            // robot along it at 85°. A crowned tyre, a round cylinder on a
            // thin core, would touch at one point everywhere, but Parry's
            // contacts for such a core proved erratic: with a core 0.1 to
            // 10 µm wide, a turn on the spot came out 0.3 % to 11 % slow and
            // a straight run drifted by 0.002 to 1.7 mm/m, and a crowned
            // castor roller ran away.
            for (place, radius, length, mu) in shoulders {
                frames.push(com * place);
                let collider = ColliderBuilder::cylinder(length / 2.0, radius - SHOULDER)
                    .position(place)
                    .active_hooks(ActiveHooks::FILTER_CONTACT_PAIRS)
                    .density(0.0)
                    .friction(mu)
                    .friction_combine_rule(CoefficientCombineRule::Min)
                    .collision_groups(ROBOT)
                    .build();
                let collider = colliders.insert_with_parent(collider, handle, &mut bodies);
                all_shoulders.push(collider);
                attached.push(collider);
            }
            parts.push(attached);
            part_frames.push(frames);
        }

        // The shell's copy on the chassis, at the shell's rest pose.
        let shell = model.links[bumper_link]
            .collisions
            .iter()
            .position(|c| c.name == "shell")
            .expect("checked by Model::parse");
        let front = parts[bumper_link][shell];
        let half = model.bumper_coverage / 2.0;
        let rear = if half < PI - SEAM {
            let collider = &colliders[front];
            let world = *bodies[links[bumper_link]].position()
                * *collider.position_wrt_parent().expect("attached above");
            let place = bodies[links[0]].position().inv_mul(&world);
            let copy = ColliderBuilder::new(collider.shared_shape().clone())
                .position(place)
                .density(0.0)
                .friction(collider.friction())
                .friction_combine_rule(CoefficientCombineRule::Min)
                .collision_groups(ROBOT)
                .active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS)
                .build();
            let handle = colliders.insert_with_parent(copy, links[0], &mut bodies);
            parts[0].push(handle);
            part_frames[0].push(origin.inverse() * place);
            handle
        } else {
            ColliderHandle::invalid()
        };
        let coverage = Coverage {
            front,
            rear,
            half,
            turn: part_frames[bumper_link][shell].rotation,
        };

        // Every joint becomes a multibody joint whose frame has its X axis
        // along the model axis, so the free coordinate is LinX or AngX.
        let mut multibody_joints = MultibodyJointSet::new();
        let mut handles = Vec::new();
        let mut stops = Vec::new();
        for joint in &model.joints {
            let frame = Pose::from_parts(
                Vector::from(joint.origin),
                match joint.kind {
                    JointKind::Fixed => Rotation::IDENTITY,
                    _ => Rotation::from_rotation_arc(Vector::X, Vector::from(joint.axis)),
                },
            );
            let (parent, child) = (links[joint.parent], links[joint.child]);
            let locked = match joint.kind {
                JointKind::Revolute => JointAxesMask::LOCKED_REVOLUTE_AXES,
                JointKind::Prismatic => JointAxesMask::LOCKED_PRISMATIC_AXES,
                JointKind::Fixed => JointAxesMask::LOCKED_FIXED_AXES,
            };
            let mut builder = GenericJointBuilder::new(locked)
                .local_frame1(bodies[parent].position().inv_mul(&frame))
                .local_frame2(bodies[child].position().inv_mul(&frame))
                .contacts_enabled(false);
            if let Some(limits) = joint.limits {
                // Rapier engages a multibody limit only once the joint is past
                // it. A rigid limit pushes it back exactly onto the stop and
                // lets go, so a wheel hanging on its stop chatters there. A
                // stop of finite stiffness settles slightly past the limit
                // and stays engaged.
                builder = builder
                    .limits(free_axis(joint.kind), limits)
                    .softness(SpringCoefficients::new(STOP_FREQUENCY, 1.0));
            }
            let handle = multibody_joints
                .insert(parent, child, builder.build(), true)
                .unwrap_or_else(|| panic!("joint {}: the model must be a tree", joint.name));
            handles.push(handle);
            if let Some(limits) = joint.limits {
                stops.push(Stop {
                    joint: handle,
                    axis: free_axis(joint.kind),
                    limits,
                });
            }
        }

        // Joint springs, damping and dry friction, once every joint is in
        // place and the coordinate layout is final. Rapier gives angular
        // coordinates a default damping; the model's values replace it, and
        // the free root keeps none, so the chassis moves only under contact
        // and gravity.
        if let Some((multibody, _)) = handles.first().and_then(|h| multibody_joints.get_mut(*h)) {
            multibody.damping_mut().fill(0.0);
        }
        let mut preloads = Vec::new();
        for (joint, handle) in model.joints.iter().zip(&handles) {
            if joint.kind == JointKind::Fixed {
                continue;
            }
            let (multibody, id) = multibody_joints.get_mut(*handle).expect("inserted above");
            let link = multibody.link_mut(id).expect("inserted above");
            if joint.spring_stiffness > 0.0 {
                let axis = free_axis(joint.kind) as usize;
                link.joint
                    .set_spring(axis, joint.spring_stiffness, joint.spring_reference);
                let (reference, stop) = (joint.spring_reference, joint.limits.unwrap_or_default());
                if (stop[1] == 0.0 && reference > 0.0) || (stop[0] == 0.0 && reference < 0.0) {
                    preloads.push(Preload {
                        joint: *handle,
                        axis,
                        stiffness: joint.spring_stiffness,
                        reference,
                    });
                }
            }
            let dof = link.assembly_id();
            // On a motor the damping is the slope of its torque line, which
            // the motor constraint applies in `step`.
            if joint.effort.is_none() {
                multibody.damping_mut()[dof] = joint.damping;
            }
            multibody.frictions_mut()[dof] = joint.friction;
            // A rotor seen through a gearbox turns with the joint's own
            // coordinate only: with the wheel held in its gearbox it turns
            // with the hub and adds nothing to the chassis' pitch.
            multibody.armature_mut()[dof] = joint.rotor_inertia;
        }

        // `Model::parse` checks that these joints exist.
        let joint = |name: &str| {
            let index = model
                .joints
                .iter()
                .position(|j| j.name == name)
                .unwrap_or_else(|| panic!("joint {name}: missing from the model"));
            (&model.joints[index], handles[index])
        };
        let wheels = ["drive_left", "drive_right"].map(|name| {
            let (drive, handle) = joint(name);
            assert!(
                model.links[drive.child].collisions.iter().any(|c| c.name == "tyre"),
                "joint {name}: the wheel has no tyre"
            );
            Wheel {
                joint: handle,
                link: drive.child,
                stall: drive.effort.unwrap_or_default(),
                damping: drive.damping,
                friction: drive.friction,
            }
        });
        let axle = {
            let [l, r] =
                ["drive_left", "drive_right"].map(|name| Vector::from(joint(name).0.origin));
            let mid = (l + r) / 2.0;
            Vector::new(mid.x, mid.y, 0.0)
        };
        let (_, bumper_handle) = joint("front_bumper_slide");
        let (swivel, swivel_handle) = joint("caster_swivel");
        // The castor's subtree, whatever order the file gives its joints in.
        let mut caster_links = vec![swivel.child];
        let mut next = 0;
        while let Some(&parent) = caster_links.get(next) {
            caster_links.extend(model.joints.iter().filter(|j| j.parent == parent).map(|j| j.child));
            next += 1;
        }
        let lds_cap = model
            .joints
            .iter()
            .position(|j| j.name == "lds_cap_press")
            .map(|i| handles[i]);

        let shoulders = all_shoulders;
        let reach = shoulders
            .iter()
            .filter_map(|&s| colliders[s].shape().as_cylinder())
            .map(|c| c.radius.hypot(c.half_height) + 0.005)
            .fold(0.0, f64::max);
        let mut dynamics = Self {
            furnishings: Vec::new(),
            soft_contacts: Vec::new(),
            pipeline: PhysicsPipeline::new(),
            params,
            islands: IslandManager::new(),
            broad_phase: DefaultBroadPhase::new(),
            narrow_phase: NarrowPhase::with_query_dispatcher(
                FreshContacts.chain(DefaultQueryDispatcher),
            ),
            bodies,
            colliders,
            impulse_joints: ImpulseJointSet::new(),
            multibody_joints,
            soft_bodies: SoftBodySet::new(),
            ccd: CCDSolver::new(),
            parts,
            part_frames,
            velocities: vec![(Vector::ZERO, Vector::ZERO); links.len()],
            links,
            origin,
            floor: Vec::new(),
            default_floor: false,
            floor_friction,
            obstacles: Vec::new(),
            ramps: Vec::new(),
            mesh_floor: None,
            mesh_trim: None,
            axle,
            wheels,
            wheel_motor: model.wheel_motor,
            suspension: [joint("suspension_left").1, joint("suspension_right").1],
            bumper: bumper_handle,
            bumper_link,
            hooks: Hooks {
                coverage,
                treads,
                shoulders,
                reach,
                surface: None,
                shift: 0.0,
                regions: None,
            },
            switches: model.bumper_switches,
            lds_cap,
            swivel: swivel_handle,
            roller: model
                .joints
                .iter()
                .position(|j| j.name == "caster_axle" && j.kind == JointKind::Revolute)
                .map(|i| handles[i]),
            caster_links,
            stops,
            preloads,
            state: State::default(),
            open: [false; 2],
            push: Vector::ZERO,
            held: None,
            forced: false,
        };
        dynamics.set_floor(None);
        dynamics.state = dynamics.read(0.0);
        dynamics
    }

    /// Replaces the floor and the obstacles by a mesh's layers, placed in
    /// the world by `map_to_world`: the floor layer with the floor's
    /// friction (the robot model's first named surface; floor regions are
    /// set after, see [`Self::set_floor_regions`]), the obstacle and trim
    /// layers as obstacles of `friction`, which floor rays meet too. With a
    /// relief set (see [`Self::set_surface`]), the floor layer carries it.
    pub fn install_mesh(&mut self, mesh: &crate::mesh_scene::MeshScene, map_to_world: Pose, friction: f64) {
        use crate::mesh_scene::Layer;
        self.set_obstacles(&[]);
        self.set_floor(Some(&[]));
        for (layer, shape) in mesh.layers() {
            let floor = layer == Layer::Floor;
            let mut collider = ColliderBuilder::new(shape.clone())
                .position(map_to_world)
                .friction(if floor { self.floor_friction } else { friction })
                .friction_combine_rule(CoefficientCombineRule::Min)
                .collision_groups(SCENE)
                .user_data(if floor { 0 } else { OBSTACLE });
            if floor && self.hooks.surface.is_some() {
                collider = collider.active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS);
            }
            let handle = self.colliders.insert(collider.build());
            if floor {
                self.floor.push(handle);
                if self.hooks.surface.is_some() {
                    self.mesh_floor = Some((handle, map_to_world.translation.z));
                }
            } else {
                self.obstacles.push(handle);
                self.ramps.push(handle);
                if layer == Layer::Trim {
                    self.mesh_trim = Some(handle);
                }
            }
        }
    }

    /// The links that touched a mesh's trim layer in the last step, with a
    /// positive normal impulse.
    #[cfg(test)]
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

    /// Adds a wall or another box that stands on the floor.
    pub fn add_box(&mut self, block: Block) {
        let handle = self.add_static(block, OBSTACLE);
        self.obstacles.push(handle);
    }

    /// Both pieces are removed on the next scene change, even for a mesh.
    /// The low plate supports the caster and reflects cliff rays, without
    /// counting as a wall contact when a wheel runs over it.
    pub(crate) fn add_dock(&mut self, dock: &crate::dock::Dock, wall_friction: f64) {
        for (block, floor) in [(&dock.upright, false), (&dock.plate, true)] {
            let [x, y, z] = block.size.map(|v| v * 0.5);
            let collider = ColliderBuilder::cuboid(x, y, z)
                .position(block.pose)
                .friction(if floor { self.floor_friction } else { wall_friction })
                .friction_combine_rule(CoefficientCombineRule::Min)
                .collision_groups(SCENE)
                .user_data(if floor { 0 } else { OBSTACLE })
                .build();
            let handle = self.colliders.insert(collider);
            self.obstacles.push(handle);
            self.ramps.push(handle);
        }
    }

    /// Adds a threshold strip: a convex trapezoid in its section, `block`'s
    /// size, with a bevel of horizontal `run` on both long sides, or with
    /// `high_right` on the left one only (the strip's local -Y is the right
    /// side looking along it, +X). Floor rays meet it.
    pub fn add_threshold(&mut self, block: Block, run: f64, high_right: bool) {
        let shape = block.threshold_shape(run, high_right).expect("positive strip dimensions");
        let handle = self.add_static(block, OBSTACLE);
        self.colliders[handle].set_shape(shape);
        self.ramps.push(handle);
        self.obstacles.push(handle);
    }

    /// Replaces every box added with [`Self::add_box`], and a mesh's
    /// obstacle layers, by these.
    pub fn set_obstacles(&mut self, blocks: &[Block]) {
        self.ramps.clear();
        self.mesh_trim = None;
        for handle in std::mem::take(&mut self.obstacles) {
            self.remove_static(handle);
        }
        for &block in blocks {
            self.add_box(block);
        }
    }

    /// Replaces the floor by the given boxes, or with `None` by the default
    /// infinite floor. The default floor, once in place, stays the same
    /// collider: a scene without a stair edge leaves the robot's floor
    /// contacts exactly as they were.
    pub fn set_floor(&mut self, blocks: Option<&[Block]>) {
        // Regions belong to the floor collider being replaced.
        self.set_floor_regions(&[]);
        if blocks.is_none() && self.default_floor {
            return;
        }
        self.mesh_floor = None;
        for handle in std::mem::take(&mut self.floor) {
            self.remove_static(handle);
        }
        self.default_floor = blocks.is_none();
        let default = [Block {
            friction: self.floor_friction,
            ..DEFAULT_FLOOR
        }];
        for &block in blocks.unwrap_or(&default) {
            let handle = self.add_static(block, 0);
            if self.hooks.surface.is_some() && (block.center[2] + block.half[2]).abs() < 1e-9 {
                self.colliders[handle].set_active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS);
            }
            self.floor.push(handle);
        }
    }

    /// Gives triangles of the mesh's floor layer (by index, with their
    /// coefficient) a friction of their own for the rolling parts (see
    /// [`Hooks::grip`]); empty clears them. With regions the shoulders join
    /// the treads in the contact-modification hook; without, no collider's
    /// flags change. The floor collider's own flag is never touched: it
    /// marks a floor that carries the relief (`relieve`, `step`,
    /// `floor_ray`). Call after `install_mesh`; replacing the floor clears
    /// the regions.
    pub fn set_floor_regions(&mut self, friction: &[(u32, f64)]) {
        if self.hooks.regions.take().is_some() {
            for &shoulder in &self.hooks.shoulders {
                let hooks = self.colliders[shoulder].active_hooks() - ActiveHooks::MODIFY_SOLVER_CONTACTS;
                self.colliders[shoulder].set_active_hooks(hooks);
            }
        }
        if friction.is_empty() {
            return;
        }
        let floor = *self
            .floor
            .iter()
            .find(|&&handle| self.colliders[handle].shape().as_trimesh().is_some())
            .expect("floor regions need a mesh floor");
        for &shoulder in &self.hooks.shoulders {
            let hooks = self.colliders[shoulder].active_hooks() | ActiveHooks::MODIFY_SOLVER_CONTACTS;
            self.colliders[shoulder].set_active_hooks(hooks);
        }
        self.hooks.regions = Some(FloorRegions { floor, friction: friction.iter().copied().collect() });
    }

    /// Sets the scene's floor relief, before its floor is built: the floor
    /// built after it carries it. A relief that appears under a robot
    /// standing on bare floor lifts the robot by the relief's height under
    /// the model origin.
    pub fn set_surface(&mut self, surface: Option<std::sync::Arc<crate::surface::Surface>>) {
        if self.hooks.surface.is_some() || surface.is_some() {
            // Recreate even the cached infinite floor when changing profiles.
            self.default_floor = false;
        }
        if self.hooks.surface.is_none() {
            if let Some(profile) = &surface {
                let [x, y, _] = self.state.origin;
                let dz = profile.profile(x, y)[0];
                if dz != 0.0 {
                    for &handle in &self.links {
                        let body = &mut self.bodies[handle];
                        body.set_translation(body.translation() + Vector::Z * dz, true);
                    }
                    self.state = self.read(self.state.attitude[2]);
                }
            }
        }
        self.hooks.surface = surface;
        self.hooks.shift = 0.0;
    }

    fn add_static(&mut self, block: Block, kind: u128) -> ColliderHandle {
        let [x, y, z] = block.half;
        self.colliders.insert(
            ColliderBuilder::cuboid(x, y, z)
                .position(Pose::from_parts(
                    Vector::from(block.center),
                    Rotation::from_rotation_z(block.yaw),
                ))
                .friction(block.friction)
                .friction_combine_rule(CoefficientCombineRule::Min)
                .collision_groups(SCENE)
                .user_data(kind)
                .build(),
        )
    }

    fn remove_static(&mut self, handle: ColliderHandle) {
        self.colliders.remove(
            handle,
            &mut self.islands,
            &mut self.bodies,
            &mut self.soft_bodies,
            false,
        );
    }

    /// Moves the robot so that its model frame stands at `(x, y)` with
    /// heading `yaw`, keeping its height, roll and pitch and its joint
    /// positions and clearing its velocities. Meant for the start of a run.
    pub fn place(&mut self, x: f64, y: f64, yaw: f64) {
        let frame = self.frame();
        let (_, pitch, roll) = frame.rotation.to_euler(EulerRot::ZYX);
        let target = Pose::from_parts(
            Vector::new(x, y, frame.translation.z),
            Rotation::from_euler(EulerRot::ZYX, yaw, pitch, roll),
        );
        let shift = target * self.frame().inverse();
        for &handle in &self.links {
            let body = &mut self.bodies[handle];
            body.set_position(shift * *body.position(), true);
            body.set_linvel(Vector::ZERO, true);
            body.set_angvel(Vector::ZERO, true);
        }
        if let Some((multibody, _)) = self.multibody_joints.get_mut(self.swivel) {
            multibody.generalized_velocity_mut().fill(0.0);
        }
        self.velocities.fill((Vector::ZERO, Vector::ZERO));
        self.state = self.read(yaw);
    }

    /// Advances one 1/400 s step with the signed bridge duties of the left
    /// and right drive held, each within ±1.
    pub fn step(&mut self, duty: [f64; 2]) {
        let motors = std::array::from_fn(|i| {
            let wheel = &self.wheels[i];
            (
                duty[i].clamp(-1.0, 1.0) * wheel.stall / wheel.damping,
                wheel.damping,
            )
        });
        self.integrate(motors, Real::MAX);
    }

    /// Drive the real wheel joints for one span. Return signed winding
    /// amperes **at the start**, so the MCU never sees a future speed.
    /// The implicit motor constraint solves the same law at every substep:
    /// τ = Kt (duty Vpack − Ke ω) / R = damping (target − ω).
    /// At zero duty the powered bridge brakes. A disconnected bridge (0 V)
    /// coasts with only gear friction, even if the rotor is still turning.
    pub(crate) fn step_powered(&mut self, duty: [f64; 2], supply_v: f64) -> [f64; 2] {
        let Some(m) = self.wheel_motor else {
            self.step(duty);
            return [0.; 2];
        };
        let damping = m.torque_nm_per_a * m.back_emf_v_per_rad_s / m.resistance_ohm;
        if supply_v == 0. {
            // Keep a finite constraint slope and allow zero motor impulse.
            self.integrate([(0., damping); 2], 0.);
            return [0.; 2];
        }
        let current = std::array::from_fn(|i| {
            if self.open[i] { 0. } else { m.current(duty[i], supply_v, self.state.wheels[i].speed) }
        });
        let motors = duty.map(|d| {
            (
                d.clamp(-1., 1.) * supply_v / m.back_emf_v_per_rad_s,
                damping,
            )
        });
        self.integrate(motors, Real::MAX);
        current
    }

    fn integrate(&mut self, motors: [(f64, f64); 2], torque_limit: f64) {
        // Rapier engages a stop only in a substep that starts past it, so a
        // joint running into its stop overshoots by up to a substep's
        // travel: 0.24 mm for the bumper shell meeting a post off its
        // centre line at 0.3 m/s, 0.35 mm at 0.42 m/s. The stop a joint
        // runs towards is moved in by a substep's travel at its speed at
        // the start of the step; the joint stops on its limit and the stop
        // goes back out as it slows. A joint resting on its stop keeps a
        // small speed into it (see STOP_FREQUENCY), a hanging wheel 0.3 mm/s,
        // which moves the stop in by a fifth of a micrometre.
        let substep = DT / self.params.num_solver_iterations as f64;
        for stop in &self.stops {
            let (_, speed) = self.joint(stop.joint);
            let [lo, hi] = stop.limits;
            let reach = (speed.abs() * substep).min((hi - lo) / 2.0);
            let limits = if speed < 0.0 {
                [lo + reach, hi]
            } else {
                [lo, hi - reach]
            };
            let (multibody, id) = self.multibody_joints.get_mut(stop.joint).expect("built in new");
            let link = multibody.link_mut(id).expect("built in new");
            link.joint.data.set_limits(stop.axis, limits);
        }
        for ((wheel, (target, damping)), open) in self.wheels.iter().zip(motors).zip(self.open) {
            let torque_limit = if open { 0. } else { torque_limit };
            let (multibody, id) = self
                .multibody_joints
                .get_mut(wheel.joint)
                .expect("built in new");
            let joint = &mut multibody.link_mut(id).expect("built in new").joint.data;
            // A connected motor can brake against the direction of drive.
            // There is no measured driver current limit.
            joint.set_motor_model(JointAxis::AngX, MotorModel::ForceBased);
            joint.set_motor_velocity(JointAxis::AngX, target, damping);
            joint.set_motor_max_force(JointAxis::AngX, torque_limit);
        }
        // A spring preloaded against a stop, as the bumper shell's 0.5 N
        // forward, would rest on the stop. Rapier holds a joint on a stop as
        // a soft constraint that lets the robot creep while it carries a
        // load: 1.2 µm/s standing still with the S50's preload on its 2 kHz
        // stop, 0.3 µm/s on a 4 kHz one, and from 10 kHz the shell chatters.
        // The spring force instead follows the model's line from
        // PRELOAD_RAMP of travel in, and over that first stretch a line
        // from zero at the stop up to it: a load below the preload moves the
        // shell by up to PRELOAD_RAMP (20 µm), where the real shell would not
        // move at all, and the stop carries nothing at rest. Each line is a
        // Rapier spring, integrated implicitly; the step takes the steep one
        // only while the joint stays on it for the whole step at its speed.
        for preload in &self.preloads {
            let (position, speed) = self.joint(preload.joint);
            let away = preload.reference.signum();
            // Travel away from the stop, now and at the end of the step.
            let travel = (-position * away).max(-(position + speed * DT) * away);
            let (stiffness, reference) = if travel <= PRELOAD_RAMP {
                (preload.stiffness * (1.0 + preload.reference.abs() / PRELOAD_RAMP), 0.0)
            } else {
                (preload.stiffness, preload.reference)
            };
            let (multibody, id) = self
                .multibody_joints
                .get_mut(preload.joint)
                .expect("built in new");
            multibody
                .link_mut(id)
                .expect("built in new")
                .joint
                .set_spring(preload.axis, stiffness, reference);
        }
        if let Some(surface) = &self.hooks.surface {
            // The floor colliders that carry the relief follow its upper
            // bound near the robot (see `Hooks::relieve`).
            let [x, y, _] = self.state.origin;
            let ceiling = surface.envelope(x, y);
            for &handle in &self.floor {
                let floor = &mut self.colliders[handle];
                let Some(cuboid) = floor.shape().as_cuboid() else { continue };
                if floor.active_hooks().contains(ActiveHooks::MODIFY_SOLVER_CONTACTS) {
                    let mut pos = floor.translation();
                    let z = ceiling - cuboid.half_extents.z;
                    if pos.z != z {
                        pos.z = z;
                        floor.set_translation(pos);
                    }
                }
            }
            if let Some((handle, base)) = self.mesh_floor {
                let floor = &mut self.colliders[handle];
                let mut pos = floor.translation();
                if pos.z != base + ceiling {
                    pos.z = base + ceiling;
                    floor.set_translation(pos);
                }
                self.hooks.shift = ceiling;
            }
        }
        if !self.furnishings.is_empty() {
            self.press_soft();
        }
        self.external_forces();
        self.pipeline.step(
            Vector::new(0.0, 0.0, -GRAVITY),
            &self.params,
            &mut self.islands,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.bodies,
            &mut self.colliders,
            &mut self.impulse_joints,
            &mut self.multibody_joints,
            &mut self.soft_bodies,
            &mut self.ccd,
            &self.hooks,
            &(),
        );
        self.velocities = self.link_velocities();
        if !self.furnishings.is_empty() {
            self.finish_soft();
        }
        self.state = self.read(self.state.attitude[2]);
    }

    pub fn state(&self) -> &State {
        &self.state
    }

    /// The free roller's actual joint coordinate about the fork axis, rad.
    /// Read by the viewer only, without modifying the solver or its state.
    pub(crate) fn roller_angle(&self) -> Option<f64> {
        self.roller.map(|h| self.joint(h).0)
    }

    /// Position and velocity in the world frame of a point fixed to the
    /// chassis, given in the model frame.
    pub fn point(&self, at: [f64; 3]) -> ([f64; 3], [f64; 3]) {
        let world = self.frame().transform_point(Vector::from(at));
        (array(world), array(self.velocity_at(0, world)))
    }

    /// Each link's centre-of-mass velocity and angular velocity from the
    /// multibody's generalized velocity and body Jacobians. On the last
    /// substep of a step Rapier integrates the poses and writes back the
    /// generalized velocity, but leaves the link bodies with the velocities
    /// of the substep before; joint speeds read from the generalized
    /// velocity would then run a substep ahead of every body velocity. The
    /// Jacobians belong to the final poses (the last forward kinematics),
    /// and each body's frame is its centre of mass (see `new`).
    fn link_velocities(&self) -> Vec<(Vector, Vector)> {
        let zero = (Vector::ZERO, Vector::ZERO);
        let Some(root) = self.multibody_joints.rigid_body_link(self.links[0]) else {
            return vec![zero; self.links.len()];
        };
        let multibody = self
            .multibody_joints
            .get_multibody(root.multibody)
            .expect("built in new");
        let qdot = multibody.generalized_velocity();
        self.links
            .iter()
            .map(|&body| {
                let id = self
                    .multibody_joints
                    .rigid_body_link(body)
                    .expect("every link is in the tree")
                    .id;
                let jacobian = multibody.body_jacobian(id);
                if jacobian.ncols() != qdot.len() {
                    // No forward kinematics yet: nothing has moved.
                    return zero;
                }
                let row = |r: usize| (0..qdot.len()).map(|c| jacobian[(r, c)] * qdot[c]).sum();
                (
                    Vector::new(row(0), row(1), row(2)),
                    Vector::new(row(3), row(4), row(5)),
                )
            })
            .collect()
    }

    /// World velocity of the material point of a link at `point`, world
    /// frame, at the end of the last step.
    fn velocity_at(&self, link: usize, point: Vector) -> Vector {
        let (linear, angular) = self.velocities[link];
        linear + angular.cross(point - self.bodies[self.links[link]].translation())
    }

    /// Distance along a ray in the world frame to the first floor surface,
    /// if one lies within `max`. Only floor boxes count: walls stand on the
    /// floor, so a ray looking down from inside the robot meets the floor
    /// first. The floor boxes are tested directly, so the answer holds
    /// also right after the scene changed, before the next step. A zero or
    /// non-finite direction sees nothing.
    ///
    /// A mesh's obstacle and trim layers and a relief's thresholds count
    /// too. On a floor that carries a relief, a ray looking down meets the
    /// relief: on a box, the relief's height; on a mesh's level face, the
    /// face's height plus the relief, each found by three fixed-point
    /// steps from the collider's hit. A stair pit keeps its own box.
    pub fn floor_ray(&self, origin: [f64; 3], direction: [f64; 3], max: f64) -> Option<f64> {
        let direction = Vector::from(direction).try_normalize()?;
        let ray = Ray::new(Vector::from(origin), direction);
        self.floor
            .iter()
            .chain(&self.ramps)
            .filter_map(|&handle| {
                let collider = &self.colliders[handle];
                if !(collider.active_hooks().contains(ActiveHooks::MODIFY_SOLVER_CONTACTS) && direction.z < 0.0) {
                    return collider.shape().cast_ray(collider.position(), &ray, max, true);
                }
                let surface = self.hooks.surface.as_ref()?;
                let mut distance;
                if collider.shape().as_cuboid().is_some() {
                    distance = collider.shape().cast_ray(collider.position(), &ray, max, true)?;
                    for _ in 0..3 {
                        let p = ray.origin + direction * distance;
                        distance = (surface.profile(p.x, p.y)[0] - origin[2]) / direction.z;
                    }
                } else {
                    let hit = collider.shape().cast_ray_and_get_normal(collider.position(), &ray, max, true)?;
                    distance = hit.time_of_impact;
                    let n = hit.normal;
                    if n.z < crate::surface::LEVEL {
                        return Some(distance);
                    }
                    let at = ray.origin + direction * distance;
                    let grade = [-n.x / n.z, -n.y / n.z];
                    for _ in 0..3 {
                        let p = ray.origin + direction * distance;
                        let face = at.z - self.hooks.shift + grade[0] * (p.x - at.x) + grade[1] * (p.y - at.y);
                        distance = (face + surface.profile(p.x, p.y)[0] - origin[2]) / direction.z;
                    }
                }
                (distance <= max).then_some(distance.max(0.0))
            })
            .min_by(f64::total_cmp)
    }

    /// Distance from a world point to the nearest wall or boundary box the
    /// solver has, zero inside one; infinite without any. For tests that
    /// check where the scene's boxes really are.
    #[cfg(test)]
    pub(crate) fn obstacle_distance(&self, at: [f64; 3]) -> f64 {
        self.obstacles
            .iter()
            .map(|&handle| {
                let collider = &self.colliders[handle];
                collider.shape().distance_to_point(collider.position(), Vector::from(at), true)
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// The model frame of the robot in the world.
    fn frame(&self) -> Pose {
        *self.bodies[self.links[0]].position() * self.origin
    }

    /// Coordinate and speed of a joint's single degree of freedom.
    fn joint(&self, handle: MultibodyJointHandle) -> (f64, f64) {
        let (multibody, id) = self.multibody_joints.get(handle).expect("built in new");
        let link = multibody.link(id).expect("built in new");
        let joint = link.joint();
        let axis = if joint.data.locked_axes.contains(JointAxesMask::LIN_X) {
            3
        } else {
            0
        };
        (joint.coords()[axis], multibody.joint_velocity(link)[0])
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
    fn manifolds(&self, link: usize, part: usize) -> Vec<Manifold> {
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
    fn support(&self, link: usize, parts: impl IntoIterator<Item = usize>) -> (f64, bool) {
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

    fn read(&self, yaw: f64) -> State {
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

impl Dynamics {
    pub(crate) fn open_wheel(&mut self, side: usize, open: bool) {
        self.open[side] = open;
    }

    pub(crate) fn push(&mut self, force: [f64; 2]) {
        self.push = Vector::new(force[0], force[1], 0.);
    }

    /// Take the chassis to a level pose of the model frame and keep it there,
    /// as a hand does: a critically damped pull that also carries the weight.
    /// The wheels hang and turn freely. `None` lets go.
    pub(crate) fn hand(&mut self, at: Option<[f64; 4]>) {
        self.held = at.map(|[x, y, yaw, z]| {
            Pose::from_parts(Vector::new(x, y, z), Rotation::from_euler(EulerRot::ZYX, yaw, 0., 0.))
        });
    }

    /// The push and the hand, on the chassis, for the coming step.
    fn external_forces(&mut self) {
        /// How fast the hand corrects, rad/s.
        const STIFFNESS: f64 = 10.0;
        /// Radius of gyration of the robot, m.
        const GYRATION: f64 = 0.11;
        if self.push == Vector::ZERO && self.held.is_none() {
            if self.forced {
                let chassis = &mut self.bodies[self.links[0]];
                chassis.reset_forces(true);
                chassis.reset_torques(true);
                self.forced = false;
            }
            return;
        }
        let (mut force, mut torque) = (self.push, Vector::ZERO);
        if let Some(target) = self.held {
            let mass: f64 = self.links.iter().map(|&l| self.bodies[l].mass()).sum();
            let frame = self.frame();
            let velocity = self.velocity_at(0, frame.translation);
            let spin = self.velocities[0].1;
            let pull = STIFFNESS * STIFFNESS * (target.translation - frame.translation) - 2. * STIFFNESS * velocity;
            force += mass * (pull + Vector::new(0., 0., GRAVITY));
            let (axis, angle) = (target.rotation * frame.rotation.inverse()).to_axis_angle();
            let angle = if angle > std::f64::consts::PI { angle - std::f64::consts::TAU } else { angle };
            torque += mass * GYRATION * GYRATION * (STIFFNESS * STIFFNESS * angle * axis - 2. * STIFFNESS * spin);
        }
        let chassis = &mut self.bodies[self.links[0]];
        chassis.reset_forces(true);
        chassis.reset_torques(true);
        chassis.add_force(force, true);
        chassis.add_torque(torque, true);
        self.forced = true;
    }

    /// Height of the model frame.
    pub(crate) fn height(&self) -> f64 {
        self.frame().translation.z
    }

    /// Set the robot at a level pose of its model frame with the chassis at
    /// rest, as a hand does. The wheels keep turning.
    pub(crate) fn hold(&mut self, x: f64, y: f64, yaw: f64, z: f64) {
        let target = Pose::from_parts(Vector::new(x, y, z), Rotation::from_euler(EulerRot::ZYX, yaw, 0., 0.));
        let shift = target * self.frame().inverse();
        for &handle in &self.links {
            let body = &mut self.bodies[handle];
            body.set_position(shift * *body.position(), true);
            body.set_linvel(Vector::ZERO, true);
            body.set_angvel(Vector::ZERO, true);
        }
        let root = self.multibody_joints.rigid_body_link(self.links[0]).map(|r| r.multibody);
        if let Some(multibody) = root.and_then(|i| self.multibody_joints.get_multibody_mut(i)) {
            multibody.generalized_velocity_mut().rows_mut(0, 6).fill(0.0);
        }
        self.velocities.fill((Vector::ZERO, Vector::ZERO));
        self.state = self.read(yaw);
    }

    /// A bench clamp at the gearbox output. Ten N·m of static friction
    /// overwhelms the motor and tyre torques, including during reversal.
    /// The joint remains in the solve and still reacts against the chassis.
    pub(crate) fn block_wheel(&mut self, side: usize, blocked: bool) {
        let wheel = &self.wheels[side];
        let (body, id) = self.multibody_joints.get_mut(wheel.joint).unwrap();
        let dof = body.link(id).unwrap().assembly_id();
        body.frictions_mut()[dof] = if blocked { 10. } else { wheel.friction };
    }

    /// Bench probe on the physical cap, independent of the commanded switch.
    /// Two newtons exceed the S50 spring's force at the estimated trigger.
    #[cfg(test)]
    pub(crate) fn press_cap(&mut self, pressed: bool) {
        let cap = super::robot::active().model.links.iter().position(|l| l.name == "lds_cap").unwrap();
        let body = &mut self.bodies[self.links[cap]];
        body.reset_forces(true);
        if pressed {
            body.add_force(-2. * Vector::Z, true);
        }
    }

    #[cfg(test)]
    /// Encode exact floating-point bits without reading Rust struct padding.
    pub(crate) fn append_mechanical_state(&self, out: &mut Vec<u8>) {
        let mut pose = |p: &Pose, v: Vector| {
            let q = p.rotation;
            for x in p
                .translation
                .to_array()
                .into_iter()
                .chain([q.x, q.y, q.z, q.w])
                .chain(v.to_array())
            {
                out.extend_from_slice(&x.to_le_bytes());
            }
        };
        for (&link, &(v, _)) in self.links.iter().zip(&self.velocities) {
            pose(self.bodies[link].position(), v);
        }
        for body in &self.furnishings {
            pose(&body.skin.pose, body.velocity);
        }
        let spins = self.velocities.iter().map(|(_, spin)| spin);
        let vertices = self.furnishings.iter().flat_map(|b| b.skin.vertices.iter());
        for v in spins.chain(vertices) {
            for x in v.to_array() {
                out.extend_from_slice(&x.to_le_bytes());
            }
        }
    }

    #[cfg(test)]
    /// Compare the ordered contents of a grid world, including the solver's
    /// contact filters. The robot and grid use balls, cylinders and boxes,
    /// whose local bounds and shape type fully determine their geometry.
    pub(crate) fn assert_same_grid_world(&self, before: &Self) {
        assert!(self.furnishings.is_empty() && self.soft_contacts.is_empty());
        assert_eq!(self.links, before.links);
        assert_eq!(self.parts, before.parts);
        assert_eq!(self.floor, before.floor);
        assert_eq!(self.obstacles, before.obstacles);
        assert!(!self.obstacles.is_empty());
        assert_eq!(self.bodies.len(), before.bodies.len());
        for ((i, a), (j, b)) in self.bodies.iter().zip(before.bodies.iter()) {
            assert_eq!(i, j);
            assert_eq!(a.body_type(), b.body_type());
            assert_eq!(a.position(), b.position());
            assert_eq!(a.mass_properties(), b.mass_properties());
            assert_eq!(a.colliders(), b.colliders());
        }
        assert_eq!(self.colliders.len(), before.colliders.len());
        for ((i, a), (j, b)) in self.colliders.iter().zip(before.colliders.iter()) {
            assert_eq!(i, j);
            assert_eq!(a.parent(), b.parent());
            assert_eq!(a.position(), b.position());
            assert_eq!(a.position_wrt_parent(), b.position_wrt_parent());
            assert_eq!(a.shape().shape_type(), b.shape().shape_type());
            assert_eq!(a.shape().compute_local_aabb(), b.shape().compute_local_aabb());
            assert_eq!(a.friction(), b.friction());
            assert_eq!(a.friction_combine_rule(), b.friction_combine_rule());
            assert_eq!(a.collision_groups(), b.collision_groups());
            assert_eq!(a.solver_groups(), b.solver_groups());
            assert_eq!(a.active_hooks(), b.active_hooks());
            assert_eq!(a.user_data, b.user_data);
        }
        let (a, b) = (&self.hooks, &before.hooks);
        assert_eq!(a.coverage.front, b.coverage.front);
        assert_eq!(a.coverage.rear, b.coverage.rear);
        assert_eq!(a.coverage.half, b.coverage.half);
        assert_eq!(a.coverage.turn, b.coverage.turn);
        assert_eq!(a.treads, b.treads);
        assert_eq!(a.shoulders, b.shoulders);
        assert_eq!((a.reach, a.shift), (b.reach, b.shift));
        assert!(a.surface.is_none() && b.surface.is_none());
        assert!(a.regions.is_none() && b.regions.is_none());
    }
}

#[cfg(test)]
pub(crate) mod rug_rig {
    include!("rug_rig.rs");
}

#[cfg(test)]
mod tests {
    use super::*;

    const S50: &str = include_str!("../../../robots/roborock-s50.sdf");

    fn s50() -> Model {
        Model::parse(S50).unwrap()
    }

    fn run(d: &mut Dynamics, seconds: f64, duty: [f64; 2]) {
        for _ in 0..(seconds * RATE).round() as usize {
            d.step(duty);
        }
    }

    const DEG: f64 = std::f64::consts::PI / 180.0;
    const WHEEL: f64 = 0.035;
    const TRACK: f64 = 0.239;
    /// Planar prediction of a wheel's rim speed at a duty: the motor's
    /// torque line less the gear friction, 0.5 m/s free speed, 0.65 N·m
    /// stall and 0.10 N·m friction.
    fn rim_speed(duty: f64) -> f64 {
        0.5 * (duty.abs() - 0.10 / 0.65).max(0.0) * duty.signum()
    }

    fn forward(s: &State) -> f64 {
        let (sin, cos) = s.attitude[2].sin_cos();
        s.velocity[0] * cos + s.velocity[1] * sin
    }

    fn speed(s: &State) -> f64 {
        s.velocity[0].hypot(s.velocity[1])
    }

    /// A robot that has settled on the default floor.
    fn settled(friction: f64) -> Dynamics {
        let mut d = Dynamics::new(&s50(), friction);
        run(&mut d, 1.0, [0.0; 2]);
        d
    }

    #[test]
    fn soft_step_restores_every_links_external_force_and_torque() {
        let furniture =
            crate::soft::parse(r#"<soft><upholstery center="0.31 0 0.1" size="0.2 0.9 0.2"/></soft>"#).unwrap();
        let mut d = settled(0.7);
        d.set_soft(&furniture, Pose::IDENTITY);
        let loads = |d: &Dynamics| {
            d.links
                .iter()
                .map(|&h| {
                    let body = &d.bodies[h];
                    (body.user_force(), body.user_torque())
                })
                .collect::<Vec<_>>()
        };
        for preload in [false, true] {
            if preload {
                // Clearing the contact should preserve another user's loads.
                let bumper = &mut d.bodies[d.links[d.bumper_link]];
                bumper.add_force(Vector::new(0.01, 0.002, -0.003), true);
                bumper.add_torque(Vector::new(1e-5, -2e-5, 3e-5), true);
            }
            let before = loads(&d);
            let mut loaded = 0;
            for step in 0..300 {
                d.step([0.65; 2]);
                loaded += usize::from(d.soft_stats(0).bumper > 0.);
                assert_eq!(loads(&d), before, "step {step}, preload {preload}");
            }
            assert!(loaded > 1, "expected sustained bumper loading, preload {preload}");
        }
    }

    #[test]
    fn rest() {
        let mut d = Dynamics::new(&s50(), 0.70);
        run(&mut d, 2.0, [0.0; 2]);
        let s = *d.state();
        let weight = 3.5 * GRAVITY;
        let loads = s.wheels[0].load + s.wheels[1].load + s.caster_load;
        println!(
            "loads {:.3} + {:.3} + castor {:.3} = {loads:.3} N of {weight:.3} N; suspension {:.3?} mm; \
             roll {:.3}° pitch {:.3}°; speed {:.2e} m/s",
            s.wheels[0].load,
            s.wheels[1].load,
            s.caster_load,
            s.suspension.map(|q| q * 1e3),
            s.attitude[0] / DEG,
            s.attitude[1] / DEG,
            speed(&s),
        );
        assert!((loads - weight).abs() < 0.01 * weight, "{loads} N");
        assert!(
            s.suspension.iter().all(|q| q.abs() < 0.0015),
            "{:?}",
            s.suspension
        );
        assert!(
            s.attitude[0].abs() < 0.5 * DEG && s.attitude[1].abs() < 0.5 * DEG,
            "{:?}",
            s.attitude
        );
        assert!(
            speed(&s) < 1e-4 && s.velocity[2].abs() < 1e-4,
            "{:?}",
            s.velocity
        );
        // Sitting still over two more seconds: no creep, no jitter, no
        // turn and no encoder motion.
        let still = held_still(&mut d, &s50(), 0.0, 2.0);
        let creep = still.moved / 2.0;
        println!(
            "creep {creep:.3e} m/s, jitter {:.2e} m/s, turned {:.1e} rad at up to {:.1e} rad/s, wheels {:.1e} {:.1e} rad",
            still.jitter, still.turned, still.spin, still.wheels[0], still.wheels[1]
        );
        assert!(creep < 1e-6 && still.jitter < 1e-4, "creep {creep:e} m/s, jitter {:e} m/s", still.jitter);
        assert!(still.turned < 1e-6 && still.spin < 1e-4, "{} {}", still.turned, still.spin);
        assert!(still.wheels.iter().all(|a| *a < 1e-5), "{:?}", still.wheels);
    }

    #[test]
    fn the_castor_roller_counts_whatever_the_joint_order() {
        // An arm between the fork and the roller, the roller's joint ahead
        // of the arm's in the file: a single pass over the joints from the
        // fork would not reach the roller.
        let reordered = S50
            .replacen(
                "    <joint name=\"caster_swivel\"",
                "    <link name=\"caster_arm\">\n      <pose>0.14 0 0.02 0 0 0</pose>\n      <inertial>\n        \
                 <mass>0.001</mass>\n        <inertia><ixx>1e-9</ixx><iyy>1e-9</iyy><izz>1e-9</izz></inertia>\n      \
                 </inertial>\n    </link>\n    <joint name=\"caster_swivel\"",
                1,
            )
            .replacen("<parent>caster_fork</parent>", "<parent>caster_arm</parent>", 1)
            .replacen(
                "    <!-- Tyre friction",
                "    <joint name=\"caster_arm_mount\" type=\"fixed\">\n      <parent>caster_fork</parent>\n      \
                 <child>caster_arm</child>\n    </joint>\n    <!-- Tyre friction",
                1,
            );
        let model = Model::parse(&reordered).unwrap();
        let order: Vec<_> = model.joints.iter().map(|j| j.name.as_str()).collect();
        assert_eq!(order[order.len() - 2..], ["caster_axle", "caster_arm_mount"]);
        let mut d = Dynamics::new(&model, 0.70);
        run(&mut d, 1.0, [0.0; 2]);
        let s = *d.state();
        let weight = model.links.iter().map(|l| l.mass).sum::<f64>() * GRAVITY;
        let loads = s.wheels[0].load + s.wheels[1].load + s.caster_load;
        println!("castor {:.3} N, loads {loads:.3} N of {weight:.3} N", s.caster_load);
        assert_eq!(d.caster_links.len(), 3);
        assert!((loads - weight).abs() < 0.01 * weight && s.caster_load > 4.0, "{loads}");
    }

    #[test]
    fn standing_still_the_chassis_does_not_rock() {
        let mut d = settled(0.70);
        run(&mut d, 2.0, [0.0; 2]);
        let mut peak = [0.0_f64; 3];
        for _ in 0..400 {
            d.step([0.0; 2]);
            for (p, w) in peak.iter_mut().zip(d.state().angular_velocity) {
                *p = p.max(w.abs());
            }
        }
        println!("largest angular velocity at rest {peak:?} rad/s");
        // A tenth of the IMU's gyroscope count of 1.07e-3 rad/s.
        assert!(peak.iter().all(|w| *w < 1e-4), "{peak:?}");
    }

    #[test]
    fn every_model_stands_level_on_the_floor() {
        let models = [
            S50,
            include_str!("../../../robots/roborock-s6-pure.sdf"),
            include_str!("../../../robots/xiaomi-mjstg1.sdf"),
        ];
        for text in models {
            let model = Model::parse(text).unwrap();
            let weight = model.links.iter().map(|l| l.mass).sum::<f64>() * GRAVITY;
            let mut d = Dynamics::new(&model, 0.70);
            run(&mut d, 2.0, [0.0; 2]);
            let s = *d.state();
            let loads = s.wheels[0].load + s.wheels[1].load + s.caster_load;
            println!(
                "{}: loads {loads:.3} N of {weight:.3} N, suspension {:.3?} mm, pitch {:.3}°, speed {:.1e} m/s",
                model.name,
                s.suspension.map(|q| q * 1e3),
                s.attitude[1] / DEG,
                speed(&s)
            );
            assert!(
                (loads - weight).abs() < 0.01 * weight,
                "{} {loads}",
                model.name
            );
            assert!(
                s.suspension.iter().all(|q| q.abs() < 0.0015),
                "{} {:?}",
                model.name,
                s.suspension
            );
            assert!(s.attitude[0].abs() < 0.5 * DEG && s.attitude[1].abs() < 0.5 * DEG);
            assert!(speed(&s) < 1e-4, "{} {:?}", model.name, s.velocity);
            assert_eq!(s.lds_cap.is_some(), model.lds_cap_trigger.is_some());
            let still = held_still(&mut d, &model, 0.0, 1.0);
            println!(
                "  then over 1 s: axle {:.1e} m, turn {:.1e} rad at up to {:.1e} rad/s, wheels {:.1e} {:.1e} rad",
                still.moved, still.turned, still.spin, still.wheels[0], still.wheels[1]
            );
            // The narrow treads rock a standing robot a little: a light one on
            // a narrow track by 1.6e-6 rad at up to 1.1e-4 rad/s, a tenth of
            // a gyroscope count.
            assert!(still.moved < 1e-6 && still.turned < 5e-6 && still.spin < 2e-4, "{}", model.name);
            assert!(still.wheels.iter().all(|a| *a < 1e-5), "{} {:?}", model.name, still.wheels);
        }
    }

    #[test]
    fn straight() {
        let mut d = settled(0.70);
        let start = *d.state();
        run(&mut d, 3.0, [0.5; 2]);
        let s = *d.state();
        let expected = rim_speed(0.5);
        let travel = s.axle[0] - start.axle[0];
        let drift = (s.axle[1] - start.axle[1]) / travel;
        println!(
            "speed {:.4} m/s (planar {expected:.4}), drift {:.3} mm/m, yaw {:.4}°, wheels {:.3?} rad/s",
            forward(&s),
            drift * 1e3,
            (s.attitude[2] - start.attitude[2]) / DEG,
            [s.wheels[0].speed, s.wheels[1].speed],
        );
        assert!(
            (forward(&s) - expected).abs() < 0.05 * expected,
            "{}",
            forward(&s)
        );
        assert!(drift.abs() < 0.002, "{drift}");
        assert!(
            (s.attitude[2] - start.attitude[2]).abs() < 0.2 * DEG,
            "{}",
            s.attitude[2]
        );
        assert!(s.wheels.iter().all(|w| !w.slipping));
        // Rolling without slip, each wheel turned through the axle's travel
        // over its radius, give or take the tread's 0.2 mm of sinking.
        for i in 0..2 {
            let turned = s.wheels[i].angle - start.wheels[i].angle;
            assert!((turned * WHEEL / travel - 1.0).abs() < 0.01, "wheel {i}: {turned} rad for {travel} m");
        }
    }

    #[test]
    fn dead_band() {
        // 0.10 × 0.65 N·m stays below the 0.10 N·m of gear friction.
        let mut d = settled(0.70);
        let start = *d.state();
        run(&mut d, 1.0, [0.10; 2]);
        let s = *d.state();
        let moved = (s.axle[0] - start.axle[0]).hypot(s.axle[1] - start.axle[1]);
        println!(
            "moved {moved:.2e} m, wheel speeds {:.2e} {:.2e}",
            s.wheels[0].speed, s.wheels[1].speed
        );
        assert!(moved < 1e-5, "{moved}");
        assert!(s.wheels.iter().all(|w| w.speed.abs() < 1e-3));
        // Nor did the wheels turn on the spot: no encoder pulse.
        for i in 0..2 {
            let turned = (s.wheels[i].angle - start.wheels[i].angle).abs();
            assert!(turned < 1e-4, "wheel {i}: {turned} rad");
        }
    }

    #[test]
    fn pivot() {
        let mut d = settled(0.70);
        let start = *d.state();
        let mut wander: f64 = 0.0;
        for _ in 0..1200 {
            d.step([-0.4, 0.4]);
            let s = d.state();
            wander = wander.max((s.axle[0] - start.axle[0]).hypot(s.axle[1] - start.axle[1]));
        }
        let s = *d.state();
        let expected = (rim_speed(0.4) - rim_speed(-0.4)) / TRACK;
        println!(
            "yaw rate {:.4} rad/s (planar {expected:.4}), axle wandered {:.2} mm, swivel {:.1}°",
            s.angular_velocity[2],
            wander * 1e3,
            s.swivel / DEG
        );
        assert!(
            (s.angular_velocity[2] - expected).abs() < 0.07 * expected,
            "{}",
            s.angular_velocity[2]
        );
        assert!(wander < 0.005, "{wander}");
        // Each wheel rolled half the track round the turn, in opposite
        // directions.
        let turn = s.attitude[2] - start.attitude[2];
        for (i, sign) in [(0, -1.0), (1, 1.0)] {
            let rolled = (s.wheels[i].angle - start.wheels[i].angle) * WHEEL;
            assert!((rolled / (sign * turn * TRACK / 2.0) - 1.0).abs() < 0.02, "wheel {i}: {rolled} m for {turn} rad");
        }
    }

    #[test]
    fn coast_and_brake() {
        let mut d = settled(0.70);
        run(&mut d, 2.0, [0.5; 2]);
        let mut last_moving = 0;
        for step in 1..=800 {
            d.step([0.0; 2]);
            if speed(d.state()) >= 1e-4 {
                last_moving = step;
            }
        }
        let stop = last_moving as f64 * DT;
        println!("stopped {stop:.4} s after the duty went to zero");
        assert!(stop < 1.0, "{stop}");
        assert!(d.state().wheels.iter().all(|w| w.speed.abs() < 1e-3));
        // Then at rest: level, still, the encoders quiet.
        let s = *d.state();
        assert!(s.attitude[0].abs() < 0.5 * DEG && s.attitude[1].abs() < 0.5 * DEG, "{:?}", s.attitude);
        let still = held_still(&mut d, &s50(), 0.0, 1.0);
        println!(
            "then over 1 s: axle {:.1e} m, turn {:.1e} rad at up to {:.1e} rad/s, wheels {:.1e} {:.1e} rad",
            still.moved, still.turned, still.spin, still.wheels[0], still.wheels[1]
        );
        assert!(still.moved < 1e-6 && still.turned < 1e-6 && still.spin < 1e-4);
        assert!(still.wheels.iter().all(|a| *a < 1e-5), "{:?}", still.wheels);
    }

    fn block(center: [f64; 3], half: [f64; 3], friction: f64) -> Block {
        Block {
            center,
            half,
            yaw: 0.0,
            friction,
        }
    }

    /// A wall whose face is at x = 0.5 m.
    fn wall(d: &mut Dynamics) {
        d.add_box(block([0.55, 0.0, 0.1], [0.05, 1.0, 0.1], 0.5));
    }

    #[test]
    fn powered_wheels_distinguish_free_towing_sliding_and_clamped_rotors() {
        let motor = s50().wheel_motor.unwrap();
        let volts = motor.reference_v;
        let sample = |d: &mut Dynamics| {
            let mut amps = [0.; 2];
            for _ in 0..400 {
                amps = d.step_powered([1.; 2], volts);
            }
            (d.state().wheels[0], amps[0], forward(d.state()))
        };
        // The dropped tyre turns against gear friction alone. No ground
        // contacts remain when the floor is taken away.
        let mut free = settled(0.7);
        free.set_floor(Some(&[]));
        let (spin, low, _) = sample(&mut free);
        assert_eq!(spin.load, 0.);
        assert!((low * motor.torque_nm_per_a - free.wheels[0].friction).abs() < 0.005);
        assert!((spin.speed * WHEEL - rim_speed(1.)).abs() < 0.01);

        // Tow a load from the chassis centre. The contact must transmit
        // about 3 N per tyre while rolling, with no synthetic current input.
        let mut tow = settled(0.7);
        tow.bodies[tow.links[0]].add_force(-6. * Vector::X, true);
        let (loaded, towing, travel) = sample(&mut tow);
        assert!(loaded.load > 0. && !loaded.slipping);
        assert!((loaded.speed * WHEEL - travel).abs() < 0.01);
        assert!(loaded.speed > 0. && loaded.speed < spin.speed);
        assert!(towing > low);

        // With the shell against a wall, the tyre can still slide. Its
        // rotation, not chassis translation, provides the back EMF.
        let mut slide = settled(0.7);
        wall(&mut slide);
        let _ = sample(&mut slide);
        let (slip, sliding, travel) = sample(&mut slide);
        assert!(slip.slipping && slip.speed > 1. && travel.abs() < 0.001);
        assert!(slip.speed < loaded.speed && sliding > towing);

        // Lock just one gearbox. Its peer must keep turning. On release the
        // clamped rotor must accelerate again under the same drive.
        let mut jam = settled(0.7);
        jam.set_floor(Some(&[]));
        jam.block_wheel(0, true);
        let initial = jam.state().wheels[0].angle;
        let (stuck, stalled, _) = sample(&mut jam);
        assert!(stuck.speed.abs() < 1e-3 && (stuck.angle - initial).abs() < 1e-3);
        assert!(stalled > sliding && (stalled - volts / motor.resistance_ohm).abs() < 1e-3);
        assert!(jam.state().wheels[1].angle > 1.);
        jam.block_wheel(0, false);
        let (released, current, _) = sample(&mut jam);
        assert!(released.speed > 1. && current < stalled);
        eprintln!(
            "free/tow/slip/lock rad/s={:?} A={:?}",
            [spin.speed, loaded.speed, slip.speed, stuck.speed],
            [low, towing, sliding, stalled]
        );
    }

    #[test]
    fn powered_wheels_respond_to_sag_reverse_drive_brake_and_open_bridge() {
        let motor = s50().wheel_motor.unwrap();
        let volts = motor.reference_v;
        let mut d = settled(0.7);
        d.set_floor(Some(&[]));
        let initial = d.state().wheels;
        let start = d.step_powered([1., -1.], volts);
        assert_eq!(
            start,
            [
                motor.current(1., volts, initial[0].speed),
                motor.current(-1., volts, initial[1].speed),
            ]
        );
        assert!(start[0] > 0. && start[1] < 0.);
        for _ in 0..100 {
            d.step_powered([1., -1.], volts);
        }
        let fast = d.state().wheels;
        assert!(fast[0].speed > 0. && fast[1].speed < 0.);
        for _ in 0..100 {
            d.step_powered([1., -1.], 0.8 * volts);
        }
        let slow = d.state().wheels;
        for i in 0..2 {
            let sag = fast[i].speed.abs() - slow[i].speed.abs();
            assert!((sag - 0.2 * volts / motor.back_emf_v_per_rad_s).abs() < 0.05);
        }
        let brake = d.step_powered([0.; 2], volts);
        assert!(brake[0] < 0. && brake[1] > 0.);
        let braking = slow[0].speed - d.state().wheels[0].speed;
        let previous = d.state().wheels[0].speed;
        assert_eq!(d.step_powered([0.; 2], 0.), [0.; 2]);
        let coasting = previous - d.state().wheels[0].speed;
        assert!(braking > coasting && coasting > 0.);
        let mut parked = settled(0.7);
        for _ in 0..400 {
            assert_eq!(parked.step_powered([0.; 2], 0.), [0.; 2]);
        }
        assert!(speed(parked.state()) < 1e-4);
    }

    #[test]
    fn missing_electrical_model_preserves_the_mechanical_path_exactly() {
        let mut model = s50();
        model.wheel_motor = None;
        let mut legacy = Dynamics::new(&model, 0.7);
        let mut fallback = Dynamics::new(&model, 0.7);
        for duty in [[0.; 2], [0.4; 2], [-0.5, 0.8], [0.; 2]] {
            for _ in 0..100 {
                legacy.step(duty);
                assert_eq!(fallback.step_powered(duty, 0.), [0.; 2]);
                assert_eq!(legacy.state(), fallback.state());
            }
        }
    }

    #[test]
    fn wall_stalls_the_wheels_and_full_duty_spins_them() {
        let mut d = settled(0.70);
        wall(&mut d);
        // The rigid shell's front sits at 0.1765 − 0.009 m from the model
        // origin. Over the run in: the deepest the shell went, the farthest
        // the rigid body went past its travel, and the contact when the
        // shell reached the switches' 4.5 mm.
        let past = |s: &State| s.origin[0] + 0.1675 - 0.5;
        let (mut deepest, mut farthest, mut at_trigger) = (0.0_f64, f64::MIN, None);
        for _ in 0..2400 {
            d.step([0.4; 2]);
            let s = d.state();
            deepest = deepest.min(s.bumper);
            farthest = farthest.max(past(s));
            if -s.bumper >= 0.0045 && at_trigger.is_none() {
                at_trigger = Some(s.bumper_contact);
            }
        }
        println!(
            "run in: shell at most {:.4} mm in, rigid body at most {:.4} mm past its travel; \
             contact at the trigger {at_trigger:?}",
            -deepest * 1e3,
            farthest * 1e3
        );
        assert!(-deepest <= 0.009 + 1e-4 && farthest < 0.0002, "{deepest} {farthest}");
        // Head on: within the 10 mm centre band, both switches close.
        assert!(at_trigger.flatten().is_some_and(|y| y.abs() < 0.010), "{at_trigger:?}");
        let s = *d.state();
        let overrun = past(&s);
        println!(
            "duty 0.4: speed {:.2e} m/s, bumper {:.3} mm, chassis past the travel {:.3} mm, \
             wheels {:.2e} {:.2e} rad/s, pitch {:.3}°",
            speed(&s),
            s.bumper * 1e3,
            overrun * 1e3,
            s.wheels[0].speed,
            s.wheels[1].speed,
            s.attitude[1] / DEG
        );
        assert!(speed(&s) < 1e-3, "{:?}", s.velocity);
        assert!(
            -s.bumper >= 0.0045 && -s.bumper <= 0.009 + 1e-4,
            "{}",
            s.bumper
        );
        assert!(overrun < 0.0002, "{overrun}");
        assert!(
            s.wheels.iter().all(|w| w.speed.abs() < 0.05 && !w.slipping),
            "{:?}",
            s.wheels
        );
        assert!(s.bumper_contact.is_some());

        let mut farthest = f64::MIN;
        for _ in 0..800 {
            d.step([1.0; 2]);
            farthest = farthest.max(past(d.state()));
        }
        assert!(farthest < 0.0002, "{farthest}");
        let s = *d.state();
        println!(
            "duty 1.0: speed {:.2e} m/s, wheels {:.3} {:.3} rad/s, slipping {:?}, pitch {:.3}°",
            speed(&s),
            s.wheels[0].speed,
            s.wheels[1].speed,
            s.wheels.map(|w| w.slipping),
            s.attitude[1] / DEG
        );
        assert!(
            s.wheels.iter().all(|w| w.slipping && w.speed > 1.0),
            "{:?}",
            s.wheels
        );
        assert!(speed(&s) < 1e-3, "{:?}", s.velocity);
    }

    #[test]
    fn pressed_against_a_wall_without_duty_it_stays_put() {
        let mut d = settled(0.70);
        wall(&mut d);
        // Drive in until the switches would close, and a firmware's
        // reaction time on.
        while -d.state().bumper < 0.0045 {
            d.step([0.52; 2]);
        }
        run(&mut d, 0.025, [0.52; 2]);
        run(&mut d, 1.0, [0.0; 2]);
        let a = *d.state();
        run(&mut d, 1.0, [0.0; 2]);
        let b = *d.state();
        let creep = (b.axle[0] - a.axle[0]).hypot(b.axle[1] - a.axle[1]);
        let turn = (b.attitude[2] - a.attitude[2]).abs();
        println!(
            "shell {:.3} mm; creep {creep:.2e} m/s, turn {turn:.2e} rad/s, wheels {:.1e} {:.1e} rad/s",
            -b.bumper * 1e3,
            b.wheels[0].speed,
            b.wheels[1].speed
        );
        assert!(-b.bumper > 0.0045 && b.bumper_contact.is_some() && b.touching);
        assert!(creep < 1e-7 && turn < 1e-7, "{creep} {turn}");
    }

    #[test]
    fn oblique_wall_touches_the_nearer_side() {
        for (yaw, side) in [(30.0 * DEG, -1.0), (-30.0 * DEG, 1.0)] {
            let mut d = Dynamics::new(&s50(), 0.70);
            d.place(0.0, 0.0, yaw);
            wall(&mut d);
            run(&mut d, 0.5, [0.0; 2]);
            let (mut first, mut trigger) = (None, None);
            for step in 0..2400 {
                d.step([0.4; 2]);
                let s = d.state();
                if let (None, Some(y)) = (first, s.bumper_contact) {
                    first = Some(y);
                }
                // The step where the shell reaches the switches' 4.5 mm.
                if -s.bumper >= 0.0045 && trigger.is_none() {
                    trigger = Some((step, s.bumper_contact));
                }
            }
            let last = d.state().bumper_contact;
            println!(
                "heading {:.0}°: first contact at y = {first:?}, at the trigger {trigger:?}, last {last:?}",
                yaw / DEG
            );
            let first = first.expect("the shell reaches the wall");
            assert!(first * side > 0.05, "{first}");
            // At the trigger only the nearer switch closes: the contact lies
            // outside the 10 mm centre band on that side.
            let (_, at) = trigger.expect("the shell reaches the trigger");
            assert!(at.is_some_and(|y| y * side > 0.010), "{at:?}");
            assert!(last.is_some_and(|y| y * side > 0.010), "{last:?}");
        }
    }

    /// Reverses at `duty` from heading `yaw` with a wall's face across the
    /// world X axis at x = -0.5 m, or along it at y = 0.1765 + `gap` with
    /// `along`; returns the largest shell displacement either way over the
    /// last two seconds, every bumper contact seen and the final state.
    /// Meeting the wall, some 2.2 s in, jolts the shell on its spring.
    fn reverse_into(yaw: f64, along: Option<f64>) -> (f64, Vec<f64>, State) {
        let mut d = Dynamics::new(&s50(), 0.70);
        d.place(0.0, 0.0, yaw);
        match along {
            Some(gap) => d.add_box(block([0.0, 0.1765 + gap + 0.05, 0.1], [2.0, 0.05, 0.1], 0.5)),
            None => d.add_box(block([-0.55, 0.0, 0.1], [0.05, 1.0, 0.1], 0.5)),
        }
        run(&mut d, 0.5, [0.0; 2]);
        let (mut shell, mut contacts) = (0.0_f64, Vec::new());
        for step in 0..2400 {
            d.step([-0.5; 2]);
            let s = d.state();
            if step >= 1600 {
                shell = shell.max(s.bumper.abs());
            }
            contacts.extend(s.bumper_contact);
        }
        (shell, contacts, *d.state())
    }

    #[test]
    fn a_wall_behind_the_robot_does_not_touch_the_bumper() {
        // Backing diagonally into a wall: the contact is at 150° on the
        // shell's circle, in the rear arc that stays on the chassis.
        let (shell, contacts, s) = reverse_into(30.0 * DEG, None);
        println!(
            "backing in at 30°: shell moved up to {:.2e} m, {} bumper contacts, touching {}, \
             origin x {:.4} m, speed {:.1e} m/s",
            shell,
            contacts.len(),
            s.touching,
            s.origin[0],
            speed(&s)
        );
        assert!(s.touching && speed(&s) < 1e-3, "{s:?}");
        assert!(contacts.is_empty(), "{:?}", &contacts[..contacts.len().min(5)]);
        assert!(shell < 2e-5, "{shell}");
        // The robot's back stops on the wall: the circle of the shell.
        let back = s.origin[0] - 0.1765 * (1.0 - 1e-3);
        assert!(back > -0.5 - 3e-4, "{back}");

        // Reversing along a wall on the left, turned 2° towards it: the
        // contact at 92° slides along the seam of the two arcs.
        let (shell, contacts, s) = reverse_into(-2.0 * DEG, Some(0.002));
        let gap = 0.1765 + 0.002 - s.origin[1];
        println!(
            "reversing along a wall: shell moved up to {:.2e} m, {} bumper contacts, \
             touching {}, centre {:.2} mm from the wall",
            shell,
            contacts.len(),
            s.touching,
            gap * 1e3
        );
        assert!(s.touching && contacts.is_empty() && shell < 2e-5, "{s:?}");
        assert!((gap - 0.1765).abs() < 3e-4, "{gap}");
    }

    #[test]
    fn a_wall_behind_a_pushed_in_shell_does_not_squeeze_it() {
        // Pressed into a wall, the shell is 9 mm back on its joint; a full
        // circle on the bumper would reach 9 mm out behind the rigid body.
        // A wall put 1 mm behind the body must not touch the shell.
        let mut d = settled(0.70);
        wall(&mut d);
        run(&mut d, 4.0, [0.4; 2]);
        let pressed = *d.state();
        let back = pressed.origin[0] - 0.1765 - 0.001;
        d.add_box(block([back - 0.05, 0.0, 0.1], [0.05, 1.0, 0.1], 0.5));
        let mut shell = [f64::MAX, f64::MIN];
        let mut fastest: f64 = 0.0;
        for step in 0..1600 {
            d.step(if step < 800 { [0.4; 2] } else { [0.0; 2] });
            let s = d.state();
            shell = [shell[0].min(s.bumper), shell[1].max(s.bumper)];
            fastest = fastest.max(speed(s));
        }
        let s = *d.state();
        println!(
            "pressed {:.3} mm, then between {:.3} and {:.3} mm, fastest {fastest:.1e} m/s; \
             at rest {:.3} mm, contact {:?}, back {:.3} mm from the wall",
            pressed.bumper * 1e3,
            shell[0] * 1e3,
            shell[1] * 1e3,
            s.bumper * 1e3,
            s.bumper_contact,
            (s.origin[0] - 0.1765 - back) * 1e3
        );
        // Nothing moves, at duty 0.4 nor at duty 0, where the gear
        // friction holds the robot against the shell's spring. With the
        // shell's full circle on the bumper, the new wall pushes the shell
        // 4 mm out.
        assert!(shell[0] > pressed.bumper - 5e-5 && shell[1] < pressed.bumper + 5e-5, "{shell:?}");
        assert!(fastest < 1e-4, "{fastest}");
        assert!(s.bumper_contact.is_some_and(|y| y.abs() < 0.01), "{s:?}");
        assert!((s.origin[0] - 0.1765 - back - 0.001).abs() < 5e-5, "{:?}", s.origin);
    }

    #[test]
    fn the_bumper_spring_holds_its_preload() {
        // A steady push on the shell, below and above the spring's 0.5 N at
        // the forward stop (450 N/m, 1.11 mm of preload travel).
        for (push, expected) in [(0.4, 0.0), (0.9, (0.9 - 0.5) / 450.0)] {
            let mut d = settled(0.70);
            let shell = d.links[d.bumper_link];
            let back = d.frame().rotation * Vector::new(-push, 0.0, 0.0);
            d.bodies[shell].add_force(back, true);
            run(&mut d, 1.0, [0.0; 2]);
            let s = *d.state();
            println!("pushed with {push} N: shell {:.4} mm in (spring line {:.4} mm)", -s.bumper * 1e3, expected * 1e3);
            assert!((-s.bumper - expected).abs() <= PRELOAD_RAMP + 2e-6, "{}", s.bumper);
            assert!(speed(&s) < 1e-4, "{:?}", s.velocity);
        }
        // Standing still, the shell rests on its stop.
        let s = *settled(0.70).state();
        assert!(s.bumper.abs() < 2e-6, "{}", s.bumper);
    }

    #[test]
    fn pressed_on_both_sides_the_shell_closes_both_switches() {
        // Two posts ahead of the shell at bearings of ±50°, met at once.
        let mut d = settled(0.70);
        let (sin, cos) = (50.0 * DEG).sin_cos();
        for side in [1.0, -1.0] {
            d.add_box(block([0.1765 * cos + 0.03, side * 0.1765 * sin, 0.1], [0.01, 0.01, 0.1], 0.5));
        }
        let mut both = None;
        for step in 0..1600 {
            d.step([0.4; 2]);
            let s = d.state();
            if -s.bumper >= 0.0045 && both.is_none() {
                both = Some((step, s.bumper_contact));
            }
        }
        let s = *d.state();
        println!(
            "two posts: shell at the trigger {both:?}, at rest {:.2} mm with contact {:?}",
            -s.bumper * 1e3,
            s.bumper_contact
        );
        assert_eq!(both.map(|b| b.1), Some(Some(0.0)));
        assert!(-s.bumper > 0.0045 && s.bumper_contact == Some(0.0), "{s:?}");
    }

    #[test]
    fn launch_slip_depends_on_the_floor() {
        for (friction, slips) in [(0.3, true), (0.8, false)] {
            let mut d = settled(friction);
            let mut trace = Vec::new();
            // The first 100 ms at full duty from rest.
            // Per step and wheel: the rim's speed ahead of the ground and
            // the wheel's slip flag.
            for _ in 0..40 {
                d.step([1.0; 2]);
                let s = *d.state();
                trace.push(s.wheels.map(|w| (w.speed * WHEEL - forward(&s), w.slipping)));
            }
            for wheel in 0..2 {
                let largest = trace.iter().map(|t| t[wheel].0).fold(f64::MIN, f64::max);
                let flagged = trace.iter().filter(|t| t[wheel].1).count();
                println!(
                    "floor {friction}, wheel {wheel}: rim ahead of the ground by up to {:.1} mm/s, \
                     flagged in {flagged} of 40 steps; after step 8 at most {:.1} mm/s",
                    largest * 1e3,
                    trace[8..].iter().map(|t| t[wheel].0).fold(f64::MIN, f64::max) * 1e3
                );
                if slips {
                    assert!(largest > 0.02, "wheel {wheel}: {largest}");
                    assert!(trace.iter().all(|t| t[wheel].0 < 0.02 || t[wheel].1), "wheel {wheel}: {trace:?}");
                } else {
                    assert!(
                        trace[8..].iter().all(|t| t[wheel].0 < 0.02 && !t[wheel].1),
                        "wheel {wheel}: {trace:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn castor_turns_round_when_the_robot_reverses() {
        let mut d = settled(0.70);
        run(&mut d, 1.0, [0.5; 2]);
        let before = *d.state();
        let mut largest: f64 = 0.0;
        let mut swivel = Vec::new();
        for _ in 0..800 {
            d.step([-0.5; 2]);
            largest = largest.max((d.state().attitude[2] - before.attitude[2]).abs());
            swivel.push(d.state().swivel);
        }
        let s = *d.state();
        let turned = (s.swivel - before.swivel).abs();
        // Settled: the swivel's rate over the last quarter second.
        let rate = (swivel[799] - swivel[699]) / (100.0 * DT);
        println!(
            "swivel turned {:.1}°, then turning at {rate:.1e} rad/s; heading kick {:.3}° (largest {:.3}°)",
            turned / DEG,
            (s.attitude[2] - before.attitude[2]) / DEG,
            largest / DEG
        );
        assert!(rate.abs() < 0.01, "{rate}");
        assert!(
            (turned - 180.0 * DEG).abs() < 25.0 * DEG,
            "{}",
            turned / DEG
        );
        assert!(largest < 5.0 * DEG, "{}", largest / DEG);
    }

    #[test]
    fn a_wheel_over_a_slot_drops_to_its_stop() {
        let mut d = Dynamics::new(&s50(), 0.70);
        // A trench along X under the left wheel, 60 mm wide.
        d.set_floor(Some(&[
            block([0.0, -2.455, -0.5], [5.0, 2.545, 0.5], 0.70),
            block([0.0, 2.575, -0.5], [5.0, 2.425, 0.5], 0.70),
        ]));
        run(&mut d, 1.0, [0.0; 2]);
        // The hanging wheel on its stop over the next second: no chatter.
        let (mut low, mut high, mut flips) = (f64::MAX, f64::MIN, 0);
        let mut last = (d.state().suspension[0], 0.0_f64);
        for _ in 0..400 {
            d.step([0.0; 2]);
            let q = d.state().suspension[0];
            (low, high) = (low.min(q), high.max(q));
            let change = q - last.0;
            if change * last.1 < 0.0 && change.abs() > 1e-7 {
                flips += 1;
            }
            last = (q, if change.abs() > 1e-7 { change } else { last.1 });
        }
        let s = *d.state();
        println!(
            "hanging wheel between {:.4} and {:.4} mm over 1 s, {flips} reversals of more than 0.1 µm",
            low * 1e3,
            high * 1e3
        );
        assert!(high - low < 2e-6 && flips == 0, "{low} {high} {flips}");
        println!(
            "suspension {:.3?} mm, origin z {:.2} mm, roll {:.2}°, loads {:.2} {:.2} castor {:.2} N",
            s.suspension.map(|q| q * 1e3),
            s.origin[2] * 1e3,
            s.attitude[0] / DEG,
            s.wheels[0].load,
            s.wheels[1].load,
            s.caster_load
        );
        assert!(
            (s.suspension[0] + 0.014).abs() < 1e-4,
            "{}",
            s.suspension[0]
        );
        assert!(
            s.origin[2] > -0.02 && speed(&s) < 1e-4,
            "{:?} {:?}",
            s.origin,
            s.velocity
        );
        assert_eq!(s.wheels[0].load, 0.0);
    }

    #[test]
    fn joints_run_past_their_stops_by_well_under_0_2_mm() {
        // The bumper shell against a post off its centre line, where the
        // shell meets its joint's stop before the rigid body meets the
        // post, at 0.3 and 0.42 m/s. Without the moving stops the shell ran
        // 0.24 and 0.35 mm past its 9 mm.
        let mut worst: f64 = 0.0;
        for duty in [0.754, 1.0] {
            for y in [0.08, 0.10, 0.12, 0.14] {
                let mut d = settled(0.70);
                let x = (0.1765_f64 * 0.1765 - y * y).sqrt() + 0.25;
                d.add_box(block([x + 0.005, y, 0.1], [0.005, 0.005, 0.1], 0.5));
                let (mut low, mut fastest) = (0.0_f64, 0.0_f64);
                for _ in 0..800 {
                    d.step([duty; 2]);
                    low = low.min(d.state().bumper);
                    fastest = fastest.max(forward(d.state()));
                }
                println!("post at y = {y}, {fastest:.3} m/s: shell {:.4} mm past its stop", (-0.009 - low) * 1e3);
                assert!(-low > 0.0089, "{low}");
                worst = worst.max(-0.009 - low);
            }
        }
        assert!(worst < 1e-4, "{worst}");


        // The left wheel dropping into a pit at 0.42 m/s: 0.055 mm past its
        // stop with the model's limits; with the moving stops the wheel
        // stops early, falls the rest of the way onto the model's limit and
        // runs 0.10 mm past.
        let mut d = Dynamics::new(&s50(), 0.70);
        d.set_floor(Some(&[
            block([0.0, -2.43, -0.5], [5.0, 2.5, 0.5], 0.70),
            block([0.0, 2.7, -0.5], [5.0, 2.5, 0.5], 0.70),
            block([-2.3, 0.135, -0.5], [2.5, 0.065, 0.5], 0.70),
            block([2.8, 0.135, -0.5], [2.5, 0.065, 0.5], 0.70),
        ]));
        run(&mut d, 0.5, [0.0; 2]);
        let mut low: f64 = 0.0;
        for _ in 0..1200 {
            d.step([1.0; 2]);
            low = low.min(d.state().suspension[0]);
        }
        println!("pit at full duty: suspension {:.4} mm past its stop", (-0.014 - low) * 1e3);
        assert!(-low > 0.0139 && -0.014 - low < 1.5e-4, "{low}");
    }

    #[test]
    fn the_orientation_quaternion_is_the_attitude() {
        // Rolled on a wheel hanging in a slot, pitched by the castor and
        // turned through more than a turn.
        let mut d = Dynamics::new(&s50(), 0.70);
        d.set_floor(Some(&[
            block([0.0, -2.455, -0.5], [5.0, 2.545, 0.5], 0.70),
            block([0.0, 2.575, -0.5], [5.0, 2.425, 0.5], 0.70),
        ]));
        run(&mut d, 1.0, [0.0; 2]);
        let mut worst: f64 = 0.0;
        let mut rolled: f64 = 0.0;
        for step in 0..3200 {
            if step == 400 {
                d.set_floor(None);
            }
            d.step(if step < 400 { [0.0; 2] } else { [-0.6, 0.6] });
            let s = d.state();
            rolled = rolled.max(s.attitude[0].abs());
            let [w, x, y, z] = s.orientation;
            let q = Rotation::from_xyzw(x, y, z, w);
            let [roll, pitch, yaw] = s.attitude;
            let euler = Rotation::from_euler(EulerRot::ZYX, yaw, pitch, roll);
            // The same rotation up to the quaternion's sign; component
            // differences rather than an angle, whose arccosine loses
            // precision near zero.
            let apart = (q - euler).length().min((q + euler).length());
            worst = worst.max(apart).max((q.length() - 1.0).abs());
        }
        let s = *d.state();
        println!(
            "roll up to {:.2}°, yaw {:.2} turns; quaternion against attitude within {worst:.1e}",
            rolled / DEG,
            s.attitude[2] / TAU
        );
        assert!(s.attitude[2] > TAU && rolled > 2.0 * DEG, "{:?}", s.attitude);
        assert!(worst < 1e-12, "{worst}");
    }

    #[test]
    fn floor_sensors_see_a_step_down_before_the_wheels_reach_it() {
        let model = s50();
        let mut d = Dynamics::new(&model, 0.70);
        let edge = 0.4;
        d.set_floor(Some(&[
            block([edge - 5.0, 0.0, -0.5], [5.0, 5.0, 0.5], 0.70),
            block([edge + 5.0, 0.0, -0.53], [5.0, 5.0, 0.5], 0.70),
        ]));
        run(&mut d, 0.5, [0.0; 2]);
        let sensors: Vec<_> = model
            .sensors
            .iter()
            .filter(|s| s.name.starts_with("cliff_front"))
            .map(|s| s.pose)
            .collect();
        assert_eq!(sensors.len(), 2);
        // Each sensor's range along its view, None when it sees no floor
        // within its 0.1 m.
        let ranges = |d: &Dynamics| -> Vec<Option<f64>> {
            let [w, x, y, z] = d.state().orientation;
            let turn = Rotation::from_xyzw(x, y, z, w);
            sensors
                .iter()
                .map(|p| {
                    let (at, _) = d.point([p[0], p[1], p[2]]);
                    d.floor_ray(at, array(turn * pose(*p).rotation * Vector::X), 0.1)
                })
                .collect()
        };
        // On the upper floor both sensors see it 15 mm below them.
        let upper = ranges(&d);
        assert!(upper.iter().all(|r| r.is_some_and(|r| (r - 0.015).abs() < 0.002)), "{upper:?}");
        let mut seen = None;
        let mut before = d.point([sensors[0][0], sensors[0][1], sensors[0][2]]).0;
        let mut worst: f64 = 0.0;
        for step in 0..4000 {
            d.step([0.25; 2]);
            let s = *d.state();
            // The sensor point's velocity against its own motion over the
            // step, once the robot runs at a steady speed: while it speeds
            // up, the velocity at the end of a step leads the step's mean.
            let (at, velocity) = d.point([sensors[0][0], sensors[0][1], sensors[0][2]]);
            let moved = (Vector::from(at) - Vector::from(before)) / DT;
            if step >= 200 {
                worst = worst.max((Vector::from(velocity) - moved).length());
            }
            before = at;
            let now = ranges(&d);
            if now.iter().any(|r| r.is_none_or(|r| r > 0.035)) {
                seen = Some((s.axle[0], now));
                break;
            }
        }
        let (axle, now) = seen.expect("the sensors reach the edge");
        println!(
            "ranges {upper:.4?} m on the upper floor, {now:.4?} m with the axle {:.1} mm before the edge; \
             point velocity within {worst:.1e} m/s of its motion",
            (edge - axle) * 1e3
        );
        assert!(axle + WHEEL < edge, "{axle}");
        // The sensor past the edge sees the lower floor, 30 mm further down.
        assert!(now.iter().any(|r| r.is_some_and(|r| (r - 0.045).abs() < 0.003)), "{now:?}");
        assert!(worst < 1e-5, "{worst}");
    }

    #[test]
    fn a_riser_against_the_castor_carries_no_floor_load() {
        // A 13 mm bar across the floor 20 mm ahead of the castor roller,
        // under the shell's 14 mm of clearance. Its face is higher than the
        // roller's axle, so it pushes the roller straight back; at duty 0.25
        // the roller stays against it. Counted as floor load, the push
        // would add some 5 N to the castor's.
        let mut d = Dynamics::new(&s50(), 0.70);
        d.set_floor(Some(&[
            block([0.0, 0.0, -0.5], [5.0, 5.0, 0.5], 0.70),
            block([0.1575 + 0.02, 0.0, 0.0065], [0.01, 0.3, 0.0065], 0.70),
        ]));
        run(&mut d, 0.5, [0.0; 2]);
        let rest = *d.state();
        run(&mut d, 1.5, [0.25; 2]);
        let s = *d.state();
        let weight = 3.5 * GRAVITY;
        let loads = s.wheels[0].load + s.wheels[1].load + s.caster_load;
        let pushed: f64 = d
            .manifolds(d.caster_links[1], 0)
            .iter()
            .filter(|m| m.normal.z.abs() < 0.1)
            .flat_map(|m| m.points.iter().map(|p| p.2 / DT))
            .sum();
        println!(
            "castor {:.2} N at rest, {:.2} N against the riser, which pushes {pushed:.2} N; \
             loads {loads:.2} N of {weight:.2} N; moved {:.1} mm, speed {:.1e} m/s",
            rest.caster_load,
            s.caster_load,
            (s.axle[0] - rest.axle[0]) * 1e3,
            speed(&s)
        );
        assert!(s.axle[0] - rest.axle[0] > 0.0095 && speed(&s) < 1e-3, "{:?}", s.axle);
        assert!(pushed > 1.0, "{pushed}");
        assert!(s.caster_load < rest.caster_load + 0.2, "{}", s.caster_load);
        assert!((loads - weight).abs() < 0.02 * weight, "{loads}");
    }

    #[test]
    fn a_wheel_beside_a_ledge_rests_on_it() {
        // The left wheel's centre over a gap, the floor's edge 5 mm to its
        // side, outside and then inside: the real 22 mm tyre overlaps the
        // ledge by 6 mm. The shoulders' clearance lowers the wheel by 0.5 mm,
        // and resting on the ledge off its centre it rolls the robot by up
        // to half a degree. The narrow tread alone drops into the gap.
        let rest = *settled(0.70).state();
        for (name, floor) in [
            ("outside", [block([0.0, -2.465, -0.5], [5.0, 2.535, 0.5], 0.70), block([0.0, 2.6245, -0.5], [5.0, 2.5, 0.5], 0.70)]),
            ("inside", [block([0.0, -2.5, -0.5], [5.0, 2.6145, 0.5], 0.70), block([0.0, 2.68, -0.5], [5.0, 2.5, 0.5], 0.70)]),
        ] {
            let mut d = Dynamics::new(&s50(), 0.70);
            d.set_floor(Some(&floor));
            run(&mut d, 2.0, [0.0; 2]);
            let s = *d.state();
            println!(
                "ledge {name}: suspension {:.2} mm (on the floor {:.2}), roll {:.2}°, loads {:.2} {:.2} castor {:.2} N",
                s.suspension[0] * 1e3,
                rest.suspension[0] * 1e3,
                s.attitude[0] / DEG,
                s.wheels[0].load,
                s.wheels[1].load,
                s.caster_load
            );
            assert!((s.suspension[0] - rest.suspension[0]).abs() < 0.001, "{:?}", s.suspension);
            assert!(s.attitude[0].abs() < 0.6 * DEG, "{:?}", s.attitude);
            assert!((s.wheels[0].load - rest.wheels[0].load).abs() < 1.5, "{:?}", s.wheels);
            assert!(speed(&s) < 1e-4, "{:?}", s.velocity);
        }
    }

    #[test]
    fn a_wheel_spun_up_turns_the_chassis_back_by_its_bare_inertia() {
        // Falling freely, the robot keeps its angular momentum: spinning
        // the wheels up turns the chassis the other way. The rotor seen
        // through the gearbox turns relative to the hub only, so the
        // chassis answers to the bare wheels' 2 × 0.000089 kg·m² of
        // the robot's 0.029 kg·m² of pitch inertia, not to the 0.0005 kg·m²
        // that wheel and rotor have together on the wheel's own joint.
        let mut d = Dynamics::new(&s50(), 0.70);
        d.set_floor(Some(&[]));
        run(&mut d, 0.3, [0.0; 2]);
        let axle = |d: &Dynamics| d.frame().rotation * Vector::Y;
        let pitch = |d: &Dynamics| d.velocities[0].1.dot(axle(d));
        let spin = |d: &Dynamics| (d.state().wheels[0].speed + d.state().wheels[1].speed) / 2.0;
        let (pitch0, spin0) = (pitch(&d), spin(&d));
        // The relative spin's own inertia, from its first step.
        d.step([1.0; 2]);
        let early = spin(&d) - spin0;
        run(&mut d, 0.1, [1.0; 2]);
        let (turned, spun) = (pitch(&d) - pitch0, spin(&d) - spin0);
        let expected = -2.0 * 0.000089 * spun / 0.029;
        // Torque over the first step: stall less the gear friction and the
        // motor's slope at the step's mean speed, against the wheel and
        // rotor together.
        let inertia = (0.65 - 0.1 - 0.0455 * early / 2.0) * DT / early;
        println!(
            "wheels spun up by {spun:.3} rad/s, chassis pitch rate {turned:.5} rad/s \
             (bare wheels {expected:.5}, wheel and rotor {:.5}); spin inertia about {inertia:.6} kg·m²",
            expected * 0.0005 / 0.000089
        );
        assert!(spun > 10.0, "{spun}");
        assert!((turned - expected).abs() < 0.05 * expected.abs(), "{turned} vs {expected}");
        assert!((inertia - 0.0005).abs() < 0.1 * 0.0005, "{inertia}");
    }

    #[test]
    fn braking_follows_the_motor_law_in_every_quadrant() {
        // Falling freely, the wheels spun up to ±10 rad/s and then driven
        // the other way at full duty: the law asks for -0.65 - 0.0455 × 10
        // = -1.105 N·m at the start, more than the 0.65 N·m stall torque.
        // The wheel's speed over 10 ms against the law's, integrated over
        // the solver's substeps with the gear friction and the 0.0005 kg·m²
        // of wheel and rotor.
        for sign in [1.0, -1.0] {
            let mut d = Dynamics::new(&s50(), 0.70);
            d.set_floor(Some(&[]));
            let hold = sign * (0.0455 * 10.0 + 0.1) / 0.65;
            run(&mut d, 0.3, [hold; 2]);
            let start = d.state().wheels[0].speed;
            let h = DT / 4.0;
            let mut law = start;
            let mut worst: f64 = 0.0;
            for _ in 0..4 {
                d.step([-sign; 2]);
                for _ in 0..4 {
                    // Implicit in the motor's slope, as the solver has it.
                    let friction = 0.1 * law.signum();
                    law = (0.0005 * law / h - sign * 0.65 - friction) / (0.0005 / h + 0.0455);
                }
                worst = worst.max((d.state().wheels[0].speed - law).abs());
            }
            let torque = -sign * 0.65 - 0.0455 * start;
            println!(
                "from {start:.3} rad/s at duty {}: {:.3} rad/s after 10 ms, the law {law:.3}; \
                 torque at the start {torque:.3} N·m",
                -sign,
                d.state().wheels[0].speed
            );
            assert!((start - sign * 10.0).abs() < 0.05, "{start}");
            assert!(worst < 0.03 * start.abs(), "{worst}");
        }
    }

    /// Kinetic energy of the whole robot, J.
    fn kinetic(d: &Dynamics, model: &Model) -> f64 {
        model
            .links
            .iter()
            .enumerate()
            .map(|(i, link)| {
                let (v, w) = d.velocities[i];
                let local = d.bodies[d.links[i]].rotation().inverse() * w;
                let [a, b, c] = link.inertia;
                0.5 * link.mass * v.length_squared() + 0.5 * (a * local.x.powi(2) + b * local.y.powi(2) + c * local.z.powi(2))
            })
            .sum()
    }

    /// What moved over `seconds` at zero duty after `settle` seconds of it.
    struct Stillness {
        /// Largest change of each wheel's angle, rad.
        wheels: [f64; 2],
        /// Largest chassis angular speed, rad/s.
        spin: f64,
        /// Largest move of the axle, m, and turn of the chassis, rad.
        moved: f64,
        turned: f64,
        /// Largest speed of the axle, m/s.
        jitter: f64,
        /// Kinetic energy at the start and its largest value after, J.
        energy: [f64; 2],
    }

    fn held_still(d: &mut Dynamics, model: &Model, settle: f64, seconds: f64) -> Stillness {
        run(d, settle, [0.0; 2]);
        let start = *d.state();
        let mut still = Stillness {
            wheels: [0.0; 2],
            spin: 0.0,
            moved: 0.0,
            turned: 0.0,
            jitter: 0.0,
            energy: [kinetic(d, model); 2],
        };
        for _ in 0..(seconds * RATE) as usize {
            d.step([0.0; 2]);
            let s = d.state();
            for i in 0..2 {
                still.wheels[i] = still.wheels[i].max((s.wheels[i].angle - start.wheels[i].angle).abs());
            }
            still.spin = still.spin.max(Vector::from(s.angular_velocity).length());
            still.moved = still.moved.max((Vector::from(s.axle) - Vector::from(start.axle)).length());
            still.jitter = still.jitter.max(Vector::from(s.velocity).length());
            let [w, x, y, z] = s.orientation;
            let [w0, x0, y0, z0] = start.orientation;
            let turn = Rotation::from_xyzw(x, y, z, w) * Rotation::from_xyzw(x0, y0, z0, w0).inverse();
            still.turned = still.turned.max(turn.to_scaled_axis().length());
            still.energy[1] = still.energy[1].max(kinetic(d, model));
        }
        still
    }

    #[test]
    fn released_in_hard_cases_nothing_drifts_or_gains_energy() {
        let model = s50();
        // `creep`: what the case may move over the 2 s, m and rad.
        let check = |name: &str, d: &mut Dynamics, creep: f64| {
            let s = held_still(d, &model, 1.0, 2.0);
            println!(
                "{name}: over 2 s the wheels turned {:.1e} and {:.1e} rad, the axle moved {:.1e} m, \
                 the chassis turned {:.1e} rad at up to {:.1e} rad/s; kinetic energy {:.2e} J, up to {:.2e} J",
                s.wheels[0], s.wheels[1], s.moved, s.turned, s.spin, s.energy[0], s.energy[1]
            );
            // An encoder pulse is 2π/262 = 0.024 rad of wheel. A joint held
            // on a soft stop keeps a small velocity into it that its stop
            // takes back every substep: a hanging wheel module reads
            // 3e-4 m/s and 7e-9 J without moving.
            assert!(s.wheels.iter().all(|a| *a < 1e-4), "{name} {:?}", s.wheels);
            assert!(s.moved < creep && s.turned < 10.0 * creep && s.spin < 1e-4, "{name}");
            assert!(s.energy[1] <= s.energy[0] * 1.01 + 1e-12, "{name} {:?}", s.energy);
        };
        // Full duty against a wall, wheels slipping, then released.
        let mut d = settled(0.70);
        wall(&mut d);
        run(&mut d, 3.0, [0.4; 2]);
        run(&mut d, 1.0, [1.0; 2]);
        check("released from full duty against a wall", &mut d, 1e-8);
        // One wheel hanging in a slot, its motor run and released.
        let mut d = Dynamics::new(&model, 0.70);
        d.set_floor(Some(&[
            block([0.0, -2.455, -0.5], [5.0, 2.545, 0.5], 0.70),
            block([0.0, 2.575, -0.5], [5.0, 2.425, 0.5], 0.70),
        ]));
        run(&mut d, 1.0, [0.0; 2]);
        run(&mut d, 0.5, [1.0, 0.0]);
        // The hanging wheel's soft stop holds it with a small velocity into
        // the stop (see STOP_FREQUENCY), and the robot, resting on its body
        // beside the slot, creeps by about 2 µm/s with its castor turning
        // at 6 mrad/s (1.6 µm/s before the review's fixes), and rises and
        // tilts as the other wheel's suspension creeps in, by 5 µm/s and
        // 9e-5 rad/s. How fast it rises depends on the order in which the
        // solver meets the contacts: the roller's shoulder collider, even
        // with its contacts switched off, changes that order from the 19th
        // step on, and the rise from 1.1 to 5.2 µm/s. With the wheel on a
        // slot bottom instead nothing moves.
        check("one wheel hanging, its motor released", &mut d, 3e-5);
        // Stopped across a 10 mm step at 30°, the right wheel on the lower
        // floor beyond it.
        let mut d = Dynamics::new(&model, 0.70);
        let (sin, cos) = (30.0 * DEG).sin_cos();
        // The step's edge through (0, -0.08), turned by 30°; below it the
        // floor is 10 mm lower.
        let edge = Vector::new(0.0, -0.08, 0.0);
        let normal = Vector::new(sin, -cos, 0.0);
        let upper = edge - normal * 5.0;
        let lower = edge + normal * 5.0;
        d.set_floor(Some(&[
            Block { center: [upper.x, upper.y, -0.5], half: [5.0, 5.0, 0.5], yaw: 30.0 * DEG, friction: 0.70 },
            Block { center: [lower.x, lower.y, -0.51], half: [5.0, 5.0, 0.5], yaw: 30.0 * DEG, friction: 0.70 },
        ]));
        run(&mut d, 1.0, [0.0; 2]);
        let s = *d.state();
        println!("across the step: roll {:.2}°, pitch {:.2}°, loads {:.2} {:.2} castor {:.2} N", s.attitude[0] / DEG, s.attitude[1] / DEG, s.wheels[0].load, s.wheels[1].load, s.caster_load);
        assert!(s.attitude[0] > 1.0 * DEG, "{:?}", s.attitude);
        check("across a tilted step edge", &mut d, 1e-8);
    }

    #[test]
    fn a_floor_ray_without_a_direction_sees_nothing() {
        let d = settled(0.70);
        assert_eq!(d.floor_ray([0.0, 0.0, 0.05], [0.0; 3], 0.1), None);
        assert_eq!(d.floor_ray([0.0, 0.0, 0.05], [f64::NAN, 0.0, -1.0], 0.1), None);
        let down = d.floor_ray([0.0, 0.0, 0.05], [0.0, 0.0, -2.0], 0.1).unwrap();
        assert!((down - 0.05).abs() < 1e-12, "{down}");
    }

    /// Drives over a floor and returns, per step, forward speed, yaw rate,
    /// vertical speed and x of the axle.
    fn trace_over(floor: &[Block], yaw: f64, duty: [f64; 2]) -> Vec<[f64; 4]> {
        let mut d = Dynamics::new(&s50(), 0.70);
        d.place(-0.2, 0.0, yaw);
        d.set_floor(Some(floor));
        run(&mut d, 0.5, [0.0; 2]);
        (0..1600)
            .map(|_| {
                d.step(duty);
                let s = d.state();
                [forward(s), s.angular_velocity[2], s.velocity[2], s.axle[0]]
            })
            .collect()
    }

    #[test]
    fn seams_between_coplanar_floor_boxes_jolt_the_robot() {
        let one = |x0: f64, x1: f64| {
            block([(x0 + x1) / 2.0, 0.0, -0.05], [(x1 - x0) / 2.0, 5.0, 0.05], 0.70)
        };
        // One seam across the path, and a floor cut into 5 cm strips as a
        // cell-by-cell cover would give, against one box of the same kind.
        let whole = [one(-5.0, 5.0)];
        let seam = [one(-5.0, 0.3), one(0.3, 5.0)];
        let strips: Vec<Block> = (-100..100)
            .map(|i| one(i as f64 * 0.05, (i + 1) as f64 * 0.05))
            .collect();
        let mut worst: [f64; 3] = [0.0; 3];
        for (yaw, duty) in [(0.0, [0.5; 2]), (30.0 * DEG, [0.5; 2]), (0.0, [0.5, 0.3])] {
            let plain = trace_over(&whole, yaw, duty);
            for (name, floor) in [("seam", &seam[..]), ("strips", &strips[..])] {
                let cut = trace_over(floor, yaw, duty);
                let mut largest = [(0.0_f64, 0usize); 3];
                for (i, (a, b)) in plain.iter().zip(&cut).enumerate() {
                    for k in 0..3 {
                        if (a[k] - b[k]).abs() > largest[k].0 {
                            largest[k] = ((a[k] - b[k]).abs(), i);
                        }
                    }
                }
                let first = plain.iter().zip(&cut).position(|(a, b)| a != b);
                println!(
                    "{name:6} heading {:3.0}° duty {duty:?}: first difference at step {first:?}; \
                     speed off by up to {:.2} mm/s (x {:.3}), yaw rate {:.3}°/s (x {:.3}), \
                     vertical speed {:.2} mm/s (x {:.3})",
                    yaw / DEG,
                    largest[0].0 * 1e3,
                    plain[largest[0].1][3],
                    largest[1].0 / DEG,
                    plain[largest[1].1][3],
                    largest[2].0 * 1e3,
                    plain[largest[2].1][3],
                );
                for k in 0..3 {
                    worst[k] = worst[k].max(largest[k].0);
                }
            }
        }
        // A wheel or the castor rolling onto the next box meets its top edge
        // before its top face: a ghost contact. This is why the engine keeps
        // the floor at z = 0 as one box wherever the scene allows it.
        println!("worst {worst:?}");
        assert!(worst[0] > 0.002 && worst[1] > 1.0 * DEG, "{worst:?}");
    }

    /// The chassis and wheel velocities come from the solver sample that
    /// the joint speeds come from, the last one of the step.
    #[test]
    fn body_velocities_belong_to_the_end_of_the_step() {
        let model = s50();
        let drive = ["drive_left", "drive_right"]
            .map(|name| model.joints.iter().find(|j| j.name == name).unwrap().clone());
        // A wheel's spin relative to its hub is its joint speed, through a
        // hard impact at full duty.
        let mut d = settled(0.70);
        wall(&mut d);
        let (mut fresh, mut stale) = (0.0_f64, 0.0_f64);
        for _ in 0..1200 {
            d.step([1.0; 2]);
            for (i, joint) in drive.iter().enumerate() {
                let axis = d.frame().rotation * Vector::from(joint.axis);
                let speed = d.state().wheels[i].speed;
                let relative = d.velocities[joint.child].1 - d.velocities[joint.parent].1;
                fresh = fresh.max((relative.dot(axis) - speed).abs());
                let [wheel, hub] = [joint.child, joint.parent].map(|l| d.bodies[d.links[l]].angvel());
                stale = stale.max(((wheel - hub).dot(axis) - speed).abs());
            }
        }
        println!("wheel spin less joint speed: {fresh:.1e} rad/s (Rapier's body velocities: {stale:.2} rad/s)");
        assert!(fresh < 1e-9, "{fresh}");

        // With one substep Rapier moves every body by DT times the velocity
        // of its biased pass, which its unbiased pass then corrects a
        // little; a velocity a substep old would be off by the whole step's
        // change. The bumper bottoming out stops the chassis in one step;
        // off the centre of mass the turn within the step adds a little.
        let mut d = settled(0.70);
        d.params.num_solver_iterations = 1;
        wall(&mut d);
        let imu = [0.11, 0.0, 0.077];
        let (mut before, _) = d.point(imu);
        let (mut worst, mut jump) = (0.0_f64, 0.0_f64);
        let mut last = Vector::from(d.point(imu).1);
        for step in 0..1200 {
            d.step([1.0; 2]);
            let (at, velocity) = d.point(imu);
            let moved = (Vector::from(at) - Vector::from(before)) / DT;
            // The first step from rest runs without warm-started friction.
            if step > 0 {
                worst = worst.max((Vector::from(velocity) - moved).length());
                jump = jump.max((Vector::from(velocity) - last).length());
            }
            (before, last) = (at, Vector::from(velocity));
        }
        println!("IMU point velocity less its finite difference: up to {worst:.2e} m/s; largest change in a step {jump:.3} m/s");
        assert!(jump > 0.25, "{jump}");
        assert!(worst < 0.06 * jump, "{worst}");
    }

    fn schedule(step: usize) -> [f64; 2] {
        match step / 250 {
            0 => [0.0, 0.0],
            1 | 2 => [0.6, 0.6],
            3 => [0.6, -0.3],
            4 => [-0.5, -0.5],
            5 => [1.0, 0.2],
            _ => [0.3, 0.35],
        }
    }

    #[test]
    fn two_runs_are_bit_identical() {
        let trace = || {
            let mut d = Dynamics::new(&s50(), 0.70);
            wall(&mut d);
            (0..2000)
                .map(|i| {
                    d.step(schedule(i));
                    bits(d.state())
                })
                .collect::<Vec<_>>()
        };
        let (a, b) = (trace(), trace());
        let first = a.iter().zip(&b).position(|(a, b)| a != b);
        assert_eq!(first, None, "runs diverge at step {first:?}");
    }

    #[test]
    fn two_instances_side_by_side_are_bit_identical() {
        // Built in the same order, then stepped in turn.
        let build = || {
            let mut d = Dynamics::new(&s50(), 0.70);
            wall(&mut d);
            d
        };
        let (mut a, mut b) = (build(), build());
        for i in 0..2000 {
            a.step(schedule(i));
            b.step(schedule(i));
            assert_eq!(bits(a.state()), bits(b.state()), "step {i}");
        }
    }

    /// Every number of a state, bit for bit, NaN payloads included.
    fn bits(s: &State) -> Vec<u64> {
        let mut out: Vec<u64> = [s.axle, s.origin, s.attitude, s.velocity, s.angular_velocity]
            .iter()
            .flatten()
            .chain(&s.orientation)
            .chain(&s.suspension)
            .chain([&s.bumper, &s.swivel, &s.caster_load])
            .map(|v| v.to_bits())
            .collect();
        for w in &s.wheels {
            out.extend([w.angle, w.speed, w.load].map(f64::to_bits));
            out.push(u64::from(w.slipping));
        }
        for v in [s.bumper_contact, s.lds_cap] {
            out.push(v.map_or(u64::MAX, f64::to_bits));
            out.push(u64::from(v.is_some()));
        }
        out.push(u64::from(s.touching));
        out
    }

    /// How deep the robot's outline reaches into `blocks`, m: the shell's
    /// circle, its front arc where the bumper has moved it, and the
    /// chassis' body cylinder, each at its bottom and top rim as roll and
    /// pitch carry them. Returns the shell's depth, the bearing of its
    /// deepest point, and the body's depth.
    fn outline_depth(d: &Dynamics, blocks: &[Block]) -> (f64, f64, f64) {
        let frame = d.frame();
        let bumper = d.state().bumper;
        let inside = |b: &Block, w: Vector| {
            let (s, c) = b.yaw.sin_cos();
            let (dx, dy) = (w.x - b.center[0], w.y - b.center[1]);
            let (lx, ly) = (c * dx + s * dy, -s * dx + c * dy);
            let (ex, ey) = (b.half[0] - lx.abs(), b.half[1] - ly.abs());
            if ex > 0.0 && ey > 0.0 { ex.min(ey) } else { 0.0 }
        };
        let (mut shell, mut at, mut body) = (0.0_f64, 0.0, 0.0_f64);
        for k in 0..360 {
            let b = k as f64 / 360.0 * TAU - PI;
            let (s, c) = b.sin_cos();
            let front = if b.abs() <= FRAC_PI_2 { bumper } else { 0.0 };
            // The shell spans 14 to 78 mm above the floor, the body 15 to
            // 80 mm.
            for (zs, zb) in [(0.014, 0.015), (0.078, 0.080)] {
                let w = frame.transform_point(Vector::new(front + 0.1765 * c, 0.1765 * s, zs));
                let q = frame.transform_point(Vector::new(-0.0045 + 0.172 * c, 0.172 * s, zb));
                for block in blocks {
                    let e = inside(block, w);
                    if e > shell {
                        (shell, at) = (e, b);
                    }
                    body = body.max(inside(block, q));
                }
            }
        }
        (shell, at, body)
    }

    #[test]
    fn the_outline_stays_out_of_walls_beside_and_behind() {
        // Walls along the robot's right side, `gap` clear of the shell, and
        // across its path at x (face).
        let right = |gap: f64| block([0.0, -(0.1765 + gap + 0.05), 0.1], [2.0, 0.05, 0.1], 0.5);
        let across = |x: f64| block([x - 0.05, 0.0, 0.1], [0.05, 2.0, 0.1], 0.5);
        // Backing off and turning at random, 0.25 s per duty pair.
        let mut rng = 0x9E37_79B9_7F4A_7C15_u64;
        let mut unit = move || {
            rng ^= rng >> 12;
            rng ^= rng << 25;
            rng ^= rng >> 27;
            (rng.wrapping_mul(0x2545F4914F6CDD1D) >> 11) as f64 / (1u64 << 53) as f64
        };
        let random: Vec<([f64; 2], f64)> =
            (0..24).map(|_| ([unit() * 1.2 - 0.6, unit() * 1.2 - 0.6], 0.25)).collect();
        // A wall face along map Y built by `scene::build` from cells: wall
        // and unknown space by turns, one and two cells thick, so the cover
        // cuts the face into boxes with seams along it; the map turned by
        // 0.6 rad against the world. And the same face as one box.
        let (w, h, cell) = (60usize, 80usize, 0.05);
        let mut grid = vec![b'.'; w * h];
        for j in 10..70 {
            grid[j * w + 40] = if j % 10 < 5 { b'#' } else { b'?' };
            if j % 20 < 10 {
                grid[j * w + 41] = b'#';
            }
        }
        let start = [1.6, 2.0, 0.6];
        let cells: Vec<Block> = crate::scene::build(w, h, cell, &grid, None, Default::default())
            .unwrap()
            .to_world(start)
            .slabs
            .iter()
            .filter(|s| matches!(s.kind, crate::scene::Kind::Wall | crate::scene::Kind::Unknown))
            .map(|s| Block { center: s.center, half: s.half, yaw: s.yaw, friction: 0.5 })
            .collect();
        // Twelve boxes along the face, the frame round the plan beyond it.
        assert!(cells.len() >= 16, "{}", cells.len());
        let world = |[x, y]: [f64; 2]| {
            let (s, c) = start[2].sin_cos();
            let (dx, dy) = (x - start[0], y - start[1]);
            [c * dx + s * dy, -s * dx + c * dy]
        };
        let centre = world([40.5 * cell, 40.0 * cell]);
        let one = vec![Block { center: [centre[0], centre[1], 0.25], half: [cell / 2.0, 1.5, 0.25], yaw: -start[2], friction: 0.5 }];
        // Beside the face, 3 mm clear, heading along it 3° into it.
        let beside = world([2.0 - 0.1765 - 0.003, 1.2]);
        let rub = (beside, PI / 2.0 - 3.0 * DEG - start[2]);
        let along = vec![([0.5, 0.5], 3.0), ([-0.5, -0.5], 3.0)];

        type Case = (&'static str, ([f64; 2], f64), Vec<Block>, Vec<([f64; 2], f64)>);
        let cases: Vec<Case> = vec![
            ("pivot, wall 5 mm off the side", ([0.0; 2], 0.0), vec![right(0.005)], vec![([0.5, -0.5], 1.0), ([-0.5, 0.5], 1.0)]),
            ("pivot, wall 1 mm off the side", ([0.0; 2], 0.0), vec![right(0.001)], vec![([0.5, -0.5], 1.0), ([-0.5, 0.5], 1.0)]),
            ("backing straight into a wall", ([0.0; 2], 0.0), vec![across(-0.3)], vec![([-0.5, -0.5], 2.5)]),
            ("backing into a wall at 30°", ([0.0; 2], 30.0 * DEG), vec![across(-0.3)], vec![([-0.5, -0.5], 2.5)]),
            ("rubbing a wall forward at 5°", ([0.0; 2], -5.0 * DEG), vec![right(0.01)], vec![([0.5, 0.5], 2.5)]),
            ("rubbing a wall backward at 5°", ([0.0; 2], 5.0 * DEG), vec![right(0.01)], vec![([-0.5, -0.5], 2.5)]),
            ("arcs backing off a wall", ([0.0; 2], 0.0), vec![right(0.002)], vec![([-0.5, 0.0], 1.0), ([0.0, -0.5], 1.0), ([-0.5, -0.2], 1.0)]),
            (
                "random, convex corner behind",
                ([0.0; 2], 0.0),
                vec![
                    block([-0.575, -0.205, 0.1], [0.4, 0.025, 0.1], 0.5),
                    block([-0.2, -0.6, 0.1], [0.025, 0.37, 0.1], 0.5),
                ],
                random.clone(),
            ),
            ("random, concave corner behind", ([0.0; 2], 0.0), vec![across(-0.19), right(0.012)], random.clone()),
            ("random, wall 3 mm off the side", ([0.0; 2], 0.0), vec![right(0.003)], random.clone()),
            ("rubbing a face of grid cells", rub, cells.clone(), along.clone()),
            ("rubbing the same face as one box", rub, one.clone(), along.clone()),
        ];
        let mut traces = Vec::new();
        for (name, (at, yaw), blocks, schedule) in cases {
            let mut d = Dynamics::new(&s50(), 0.70);
            d.place(at[0], at[1], yaw);
            for b in &blocks {
                d.add_box(*b);
            }
            run(&mut d, 0.5, [0.0; 2]);
            let (mut shell, mut bearing, mut body, mut touched, mut trace) = (0.0_f64, 0.0, 0.0_f64, 0, Vec::new());
            for (duty, seconds) in schedule {
                for _ in 0..(seconds * RATE) as usize {
                    d.step(duty);
                    let (e, b, q) = outline_depth(&d, &blocks);
                    if e > shell {
                        (shell, bearing) = (e, b);
                    }
                    body = body.max(q);
                    touched += usize::from(d.state().touching);
                    trace.push(d.state().axle);
                }
            }
            println!(
                "{name:34} shell {:.3} mm deep at {:6.1}°, body {:.3} mm; touching {:4.2} of the time",
                shell * 1e3,
                bearing / DEG,
                body * 1e3,
                touched as f64 / trace.len() as f64
            );
            // A turn on the spot keeps the circle where it is: the pivots
            // need not touch the wall beside them.
            assert!(touched > 0 || name.starts_with("pivot"), "{name}: never touched");
            assert!(shell < 5e-4 && body < 5e-4, "{name}: shell {shell} body {body}");
            traces.push(trace);
        }
        // The seams of the cell cover leave the robot's path along the face
        // as it is along one box.
        let (cells, one) = (&traces[traces.len() - 2], &traces[traces.len() - 1]);
        let apart = cells.iter().zip(one).map(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1])).fold(0.0, f64::max);
        println!("cell cover against one box: paths at most {:.3} mm apart", apart * 1e3);
        assert!(apart < 1e-3, "{apart}");
    }

    /// The host-independent part of the timing measurement below: the
    /// schedule runs to the end and leaves a finite state.
    #[test]
    fn four_thousand_steps_leave_a_finite_state() {
        let mut d = Dynamics::new(&s50(), 0.70);
        for i in 0..4000 {
            d.step(schedule(i % 2000));
        }
        let s = d.state();
        let finite = [s.axle, s.origin, s.attitude, s.velocity, s.angular_velocity]
            .iter()
            .flatten()
            .chain(&s.orientation)
            .chain(&s.suspension)
            .chain([&s.bumper, &s.swivel, &s.caster_load])
            .chain(s.wheels.iter().flat_map(|w| [&w.angle, &w.speed, &w.load]))
            .all(|v| v.is_finite());
        assert!(finite, "{s:?}");
    }

    /// A wall-clock measurement, not a correctness test: it fails on a loaded
    /// machine, so it only runs on request, alone on the processor:
    /// `cargo test --release -- --ignored --nocapture four_thousand_steps_time`
    #[test]
    #[ignore = "wall-clock measurement; run with --ignored --nocapture"]
    fn four_thousand_steps_time_measurement() {
        // The best of five runs: the first runs overlap the others.
        let mut times = Vec::new();
        for _ in 0..5 {
            let mut d = Dynamics::new(&s50(), 0.70);
            let start = std::time::Instant::now();
            for i in 0..4000 {
                d.step(schedule(i % 2000));
            }
            times.push(start.elapsed().as_secs_f64());
        }
        let best = times.iter().copied().fold(f64::MAX, f64::min);
        println!(
            "4000 steps in {times:.3?} s, best {:.1} µs per step",
            best * 1e6 / 4000.0
        );
        assert!(best < 0.5, "{times:?}");
    }

    const MODELS: [&str; 3] = [
        S50,
        include_str!("../../../robots/roborock-s6-pure.sdf"),
        include_str!("../../../robots/xiaomi-mjstg1.sdf"),
    ];

    /// A closed box of a mesh layer, twelve triangles wound outwards, in a
    /// frame turned by `yaw` about +Z through `c`: `u` along the turned X
    /// axis, `v` along the turned Y axis.
    fn mesh_box(rows: &mut Vec<[f64; 9]>, c: [f64; 2], yaw: f64, [u0, u1]: [f64; 2], [v0, v1]: [f64; 2], [z0, z1]: [f64; 2]) {
        let (s, k) = yaw.sin_cos();
        let at = |u: f64, v: f64, z: f64| [c[0] + u * k - v * s, c[1] + u * s + v * k, z];
        let mut quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| {
            for t in [[a, b, c], [a, c, d]] {
                rows.push([t[0][0], t[0][1], t[0][2], t[1][0], t[1][1], t[1][2], t[2][0], t[2][1], t[2][2]]);
            }
        };
        quad(at(u1, v0, z0), at(u1, v1, z0), at(u1, v1, z1), at(u1, v0, z1));
        quad(at(u0, v0, z0), at(u0, v0, z1), at(u0, v1, z1), at(u0, v1, z0));
        quad(at(u0, v1, z0), at(u1, v1, z0), at(u1, v1, z1), at(u0, v1, z1));
        quad(at(u0, v0, z0), at(u0, v0, z1), at(u1, v0, z1), at(u1, v0, z0));
        quad(at(u0, v0, z1), at(u1, v0, z1), at(u1, v1, z1), at(u0, v1, z1));
        quad(at(u0, v0, z0), at(u0, v1, z0), at(u1, v1, z0), at(u1, v0, z0));
    }

    /// A mesh floor of boards 10 mm thick on a sub-floor, the top at z = 0:
    /// one board, or two with a groove `gap` wide and 10 mm deep between
    /// them, its near edge through `c` and its normal at `yaw`.
    fn boards(c: [f64; 2], yaw: f64, gap: Option<f64>) -> crate::mesh_scene::MeshScene {
        let mut rows = Vec::new();
        mesh_box(&mut rows, c, yaw, [-5.0, 5.0], [-5.0, 5.0], [-0.3, -0.01]);
        match gap {
            Some(gap) => {
                mesh_box(&mut rows, c, yaw, [-5.0, 0.0], [-5.0, 5.0], [-0.01, 0.0]);
                mesh_box(&mut rows, c, yaw, [gap, 5.0], [-5.0, 5.0], [-0.01, 0.0]);
            }
            None => mesh_box(&mut rows, c, yaw, [-5.0, 5.0], [-5.0, 5.0], [-0.01, 0.0]),
        }
        crate::mesh_scene::MeshScene::new(crate::mesh_scene::tests::patch(&rows), None, None)
    }

    /// Largest sideways force of the scene on the castor's parts in the
    /// last step, N: contacts whose normal is more than about 45° off the
    /// vertical.
    fn castor_side_force(d: &Dynamics) -> f64 {
        d.caster_links
            .iter()
            .flat_map(|&link| (0..d.parts[link].len()).map(move |part| (link, part)))
            .flat_map(|(link, part)| d.manifolds(link, part))
            .filter(|m| m.normal.z < SUPPORT)
            .map(|m| m.points.iter().map(|p| p.2.max(0.0)).sum::<f64>() / DT)
            .fold(0.0, f64::max)
    }

    #[test]
    fn a_roller_does_not_drop_into_a_groove_narrower_than_itself_running_nearly_along_it() {
        // Every model, driven straight at duty 0.5 with its heading 10° and
        // 5° off a 10 mm deep groove between two boards of a mesh floor,
        // the roller meeting the groove 0.1 m ahead of its start. A roller
        // of the model's width cannot enter a groove narrower than itself;
        // it rolls on both of its edges, no lower than its shoulders'
        // clearance, and crosses. A 20 µm tread alone dropped to the groove's
        // bottom, its walls held it and steered the robot along the groove.
        for text in MODELS {
            let model = Model::parse(text).unwrap();
            let axle = model.joints.iter().find(|j| j.name == "caster_axle").unwrap();
            let roller = axle.child;
            let width = match model.links[roller].collisions[0].shape {
                Shape::Cylinder { length, .. } => length,
                _ => panic!("{}: the roller is a cylinder", model.name),
            };
            let ahead = model.links[roller].pose[0];
            for gap in [0.0015, 0.005] {
                assert!(gap < width, "{} {width}", model.name);
                for angle in [80.0, 85.0] {
                    let theta = angle * DEG;
                    let (sn, cs) = theta.sin_cos();
                    let edge = [ahead + 0.1, 0.0];
                    let mut d = Dynamics::new(&model, 0.70);
                    d.install_mesh(&boards(edge, theta, Some(gap)), Pose::IDENTITY, 0.5);
                    run(&mut d, 0.3, [0.0; 2]);
                    let centre = |d: &Dynamics| d.bodies[d.links[roller]].translation();
                    let rest = centre(&d).z;
                    let yaw = d.state().attitude[2];
                    let swivel = d.state().swivel;
                    let (mut drop, mut side, mut turned, mut across) = (0.0_f64, 0.0_f64, 0.0_f64, f64::MIN);
                    for _ in 0..1600 {
                        d.step([0.5; 2]);
                        let c = centre(&d);
                        // Across the groove: from its near edge along its normal.
                        across = across.max((c.x - edge[0]) * cs + (c.y - edge[1]) * sn);
                        drop = drop.max(rest - c.z);
                        side = side.max(castor_side_force(&d));
                        turned = turned.max((d.state().swivel - swivel).abs());
                        if across > gap + 0.02 {
                            break;
                        }
                    }
                    let s = *d.state();
                    println!(
                        "{:20} groove {:.1} mm at {angle}°: roller {:.1} mm past the far edge, dropped {:.3} mm, \
                         castor side force up to {side:.2} N, swivel by up to {:.1}°, heading {:+.2}°, pitch {:+.2}°",
                        model.name,
                        gap * 1e3,
                        (across - gap) * 1e3,
                        drop * 1e3,
                        turned / DEG,
                        (s.attitude[2] - yaw) / DEG,
                        s.attitude[1] / DEG
                    );
                    assert!(across > gap + 0.02, "{} {gap} {angle}: {across}", model.name);
                    assert!(drop < 0.001, "{} {gap} {angle}: {drop}", model.name);
                    // Nor do the groove's edges hold the roller sideways.
                    assert!(side < 2.0, "{} {gap} {angle}: {side}", model.name);
                }
            }
        }
    }

    /// The IMU's gyroscope count, rad/s (`imu::bosch_raw`).
    const GYRO_COUNT: f64 = 0.001_065_910_91;

    /// Pivot, straight run and rest of `held_still`, as the default-floor
    /// tests above measure them, on the default floor or on a mesh floor.
    struct Flat {
        /// Yaw rate at the end of 3 s at duty ±0.4, rad/s; largest wander
        /// of the axle, m; castor swivel at the end, rad, and its rate over
        /// the last 0.5 s, rad/s.
        pivot: [f64; 4],
        /// 3 s at duty 0.5: speed, m/s; sideways drift per metre; heading
        /// change, rad.
        straight: [f64; 3],
        /// Largest roll, pitch and yaw rate over 2 s at rest, rad/s.
        rest: [f64; 3],
    }

    fn flat(model: &Model, mesh: Option<&crate::mesh_scene::MeshScene>) -> Flat {
        let fresh = || {
            let mut d = Dynamics::new(model, 0.70);
            if let Some(mesh) = mesh {
                d.install_mesh(mesh, Pose::IDENTITY, 0.5);
            }
            run(&mut d, 1.0, [0.0; 2]);
            d
        };
        let mut d = fresh();
        let start = *d.state();
        let mut wander: f64 = 0.0;
        let mut swivel = Vec::new();
        for _ in 0..1200 {
            d.step([-0.4, 0.4]);
            let s = d.state();
            wander = wander.max((s.axle[0] - start.axle[0]).hypot(s.axle[1] - start.axle[1]));
            swivel.push(s.swivel);
        }
        let s = *d.state();
        let pivot = [s.angular_velocity[2], wander, s.swivel, (swivel[1199] - swivel[999]) / (200.0 * DT)];
        let mut d = fresh();
        let start = *d.state();
        run(&mut d, 3.0, [0.5; 2]);
        let s = *d.state();
        let travel = s.axle[0] - start.axle[0];
        let straight = [forward(&s), (s.axle[1] - start.axle[1]) / travel, s.attitude[2] - start.attitude[2]];
        let mut d = fresh();
        run(&mut d, 1.0, [0.0; 2]);
        let mut rest = [0.0_f64; 3];
        for _ in 0..800 {
            d.step([0.0; 2]);
            for (p, w) in rest.iter_mut().zip(d.state().angular_velocity) {
                *p = p.max(w.abs());
            }
        }
        Flat { pivot, straight, rest }
    }

    #[test]
    fn on_a_mesh_floor_the_robot_turns_runs_and_stands_as_on_the_default_floor() {
        // The default floor skips the shoulders' contact pairs (see Hooks);
        // a mesh floor keeps them, and they stay clear of its flat top. The
        // board's top face is two triangles whose shared edge runs 1.4 m from
        // the robot. Running over that edge at 45° the robot drifts by about
        // 2 mm/m, with or without the rollers' shoulders and the treads' side
        // contacts: the internal edge, not the rolling parts.
        let mesh = boards([0.0, 2.0], 0.0, None);
        let expected = (rim_speed(0.4) - rim_speed(-0.4)) / TRACK;
        let mut rows = Vec::new();
        for (name, floor) in [("default floor", None), ("mesh floor", Some(&mesh))] {
            let f = flat(&s50(), floor);
            println!(
                "{name:13}: pivot {:.4} rad/s (planar {expected:.4}), wander {:.2} mm, swivel {:.1}° turning at {:.1e} rad/s; \
                 straight {:.4} m/s, drift {:.3} mm/m, heading {:+.4}°; at rest up to {:.1e} {:.1e} {:.1e} rad/s \
                 ({:.3} {:.3} {:.3} gyroscope counts)",
                f.pivot[0],
                f.pivot[1] * 1e3,
                f.pivot[2] / DEG,
                f.pivot[3],
                f.straight[0],
                f.straight[1] * 1e3,
                f.straight[2] / DEG,
                f.rest[0],
                f.rest[1],
                f.rest[2],
                f.rest[0] / GYRO_COUNT,
                f.rest[1] / GYRO_COUNT,
                f.rest[2] / GYRO_COUNT,
            );
            assert!((f.pivot[0] - expected).abs() < 0.07 * expected, "{name}: {}", f.pivot[0]);
            assert!(f.pivot[1] < 0.005 && f.pivot[3].abs() < 0.01, "{name}: {:?}", f.pivot);
            assert!(f.straight[1].abs() < 0.002 && f.straight[2].abs() < 0.2 * DEG, "{name}: {:?}", f.straight);
            assert!(f.rest.iter().all(|w| *w < 1e-4), "{name}: {:?}", f.rest);
            rows.push(f);
        }
        // Within a few per cent of each other.
        let (a, b) = (&rows[0], &rows[1]);
        assert!((a.pivot[0] - b.pivot[0]).abs() < 0.02 * a.pivot[0], "{} {}", a.pivot[0], b.pivot[0]);
        assert!((a.straight[0] - b.straight[0]).abs() < 0.02 * a.straight[0], "{} {}", a.straight[0], b.straight[0]);
    }
}
