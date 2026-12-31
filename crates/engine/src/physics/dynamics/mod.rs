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

use crate::description::{JointKind, Model, Shape, Travel};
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

mod assembly;
mod contact_rules;
mod contacts;
mod drive_motor;
mod interventions;
mod scene_colliders;
mod step;
#[cfg(test)]
use assembly::{free_axis, pose};
use contact_rules::*;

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
/// Stiffness of a stop that a load holds a joint on, N/m: a wheel carrying
/// 4 N more than its spring gives sinks 40 µm into it.
const LOADED_STOP_STIFFNESS: f64 = 1e5;
/// How far past such a stop the joint's own limit stays, as a backstop, m.
const LOADED_STOP_BACKSTOP: f64 = 0.002;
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
    /// Suspension height, left and right, m; positive retracts the wheel into
    /// the shell. See [`Travel`].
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

/// A joint's end stops. See `step`.
struct Stop {
    joint: MultibodyJointHandle,
    axis: JointAxis,
    limits: [f64; 2],
}

/// A joint that rests on a stop at its model position, where the step makes
/// its spring stand for the stop: held there by the spring itself, as the
/// bumper shell is forward, or by the load on it against the spring, as a
/// wheel that is pushed fully in while the robot stands.
struct Preload {
    joint: MultibodyJointHandle,
    axis: usize,
    stiffness: f64,
    /// Spring reference: beyond the stop when the spring holds the joint on
    /// it, short of it when the load does.
    reference: f64,
    /// Where a load holds the joint on its stop: the wheel's height for each
    /// unit of the joint's coordinate, which turns the stop's stiffness at the
    /// wheel into the joint's.
    loaded: Option<f64>,
}

mod compliant;
#[cfg(test)]
#[path = "tests/soft_contact.rs"]
mod soft_contact;

pub struct Dynamics {
    pub(crate) furnishings: Vec<crate::physics::soft::Furnishing>,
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
    wheel_motor: Option<crate::description::WheelMotor>,
    suspension: [MultibodyJointHandle; 2],
    travel: [Travel; 2],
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

fn array(v: Vector) -> [f64; 3] {
    [v.x, v.y, v.z]
}

impl Dynamics {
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
                if !(collider
                    .active_hooks()
                    .contains(ActiveHooks::MODIFY_SOLVER_CONTACTS)
                    && direction.z < 0.0)
                {
                    return collider
                        .shape()
                        .cast_ray(collider.position(), &ray, max, true);
                }
                let surface = self.hooks.surface.as_ref()?;
                let mut distance;
                if collider.shape().as_cuboid().is_some() {
                    distance = collider
                        .shape()
                        .cast_ray(collider.position(), &ray, max, true)?;
                    for _ in 0..3 {
                        let p = ray.origin + direction * distance;
                        distance = (surface.profile(p.x, p.y)[0] - origin[2]) / direction.z;
                    }
                } else {
                    let hit = collider.shape().cast_ray_and_get_normal(
                        collider.position(),
                        &ray,
                        max,
                        true,
                    )?;
                    distance = hit.time_of_impact;
                    let n = hit.normal;
                    if n.z < crate::scene::floor_relief::LEVEL {
                        return Some(distance);
                    }
                    let at = ray.origin + direction * distance;
                    let grade = [-n.x / n.z, -n.y / n.z];
                    for _ in 0..3 {
                        let p = ray.origin + direction * distance;
                        let face = at.z - self.hooks.shift
                            + grade[0] * (p.x - at.x)
                            + grade[1] * (p.y - at.y);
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
                collider
                    .shape()
                    .distance_to_point(collider.position(), Vector::from(at), true)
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
}

impl Dynamics {
    /// Height of the model frame.
    pub(crate) fn height(&self) -> f64 {
        self.frame().translation.z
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
            assert_eq!(
                a.shape().compute_local_aabb(),
                b.shape().compute_local_aabb()
            );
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
#[path = "tests/rug_edge.rs"]
pub(crate) mod rug_edge;

#[cfg(test)]
mod tests;

/// The speed a robot reaches straight ahead at full duty on its default floor,
/// m/s, its motors fed by `supply_v`, or by their reference voltage.
#[cfg(test)]
pub(crate) fn top_speed(model: &Model, supply_v: Option<f64>) -> f64 {
    let mut dynamics = Dynamics::new(model, model.floor_friction.first().map_or(0.7, |f| f.1[0]));
    for _ in 0..(3.0 * RATE) as usize {
        match supply_v {
            Some(volts) => {
                dynamics.step_powered([1.0; 2], volts);
            }
            None => dynamics.step([1.0; 2]),
        }
    }
    let velocity = dynamics.state().velocity;
    velocity[0].hypot(velocity[1])
}
