// SPDX-License-Identifier: Apache-2.0
//! The robot as a multibody, built from its model.

use super::*;

/// Rapier pose of a model pose `[x, y, z, roll, pitch, yaw]`.
pub(super) fn pose([x, y, z, roll, pitch, yaw]: [f64; 6]) -> Pose {
    Pose::from_parts(
        Vector::new(x, y, z),
        Rotation::from_euler(EulerRot::ZYX, yaw, pitch, roll),
    )
}

/// The free coordinate of a joint whose frame has X along its axis.
pub(super) fn free_axis(kind: JointKind) -> JointAxis {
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
        // `Model::parse` checks the bumper joint and its shell.
        let bumper_link = model
            .joints
            .iter()
            .find(|j| j.name == "front_bumper_slide")
            .map(|j| j.child)
            .expect("checked by Model::parse");
        let mut built = add_links(model, &mut bodies, &mut colliders);
        let coverage = copy_shell(model, bumper_link, &mut built, &mut bodies, &mut colliders);
        let Built {
            links,
            parts,
            part_frames,
            origin,
            treads,
            shoulders: all_shoulders,
        } = built;
        let levers = stop_levers(model);
        let (mut multibody_joints, handles, stops) = add_joints(model, &links, &bodies, &levers);
        let preloads = tune_joints(model, &handles, &levers, &mut multibody_joints);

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
                model.links[drive.child]
                    .collisions
                    .iter()
                    .any(|c| c.name == "tyre"),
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
            caster_links.extend(
                model
                    .joints
                    .iter()
                    .filter(|j| j.parent == parent)
                    .map(|j| j.child),
            );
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
                RobotContacts.chain(DefaultQueryDispatcher),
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
            travel: model.travel(),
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
        dynamics.state = dynamics.state_with_contacts(0.0);
        dynamics
    }
}

/// The bodies and colliders of the model's links, in model order.
struct Built {
    links: Vec<RigidBodyHandle>,
    parts: Vec<Vec<ColliderHandle>>,
    part_frames: Vec<Vec<Pose>>,
    /// The model frame in the chassis body's frame.
    origin: Pose,
    /// The narrow treads of the rolling parts, and their shoulders.
    treads: Vec<ColliderHandle>,
    shoulders: Vec<ColliderHandle>,
}

/// One body per link, with its colliders.
fn add_links(model: &Model, bodies: &mut RigidBodySet, colliders: &mut ColliderSet) -> Built {
    let mut links = Vec::new();
    let mut parts = Vec::new();
    let mut part_frames = Vec::new();
    let mut origin = Pose::IDENTITY;
    let (mut treads, mut all_shoulders) = (Vec::new(), Vec::new());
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
                    let place = place * Pose::from_rotation(Rotation::from_rotation_x(FRAC_PI_2));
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
                    // The tread lies where the tyre bears, which need not be
                    // the middle of its width: the robot turns about the
                    // places its tyres bear on, not their middles. Outward is
                    // the side of the robot the link is on.
                    let tread = if rolls && collision.bearing_offset != 0.0 {
                        let out = axis.y.signum() * link.pose[1].signum();
                        let offset = out * collision.bearing_offset;
                        place * Pose::from_translation(Vector::new(0.0, offset, 0.0))
                    } else {
                        place
                    };
                    (
                        ColliderBuilder::cylinder(width / 2.0, radius).position(tread),
                        rolls,
                    )
                }
                Shape::Sphere { radius } => (ColliderBuilder::ball(radius).position(place), false),
                Shape::Box { size: [x, y, z] } => (
                    ColliderBuilder::cuboid(x / 2.0, y / 2.0, z / 2.0).position(place),
                    false,
                ),
            };
            frames.push(com * shape.position);
            let collider = shape
                .active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS)
                .density(0.0)
                .friction(collision.mu)
                .friction_combine_rule(CoefficientCombineRule::Min)
                .collision_groups(ROBOT)
                .build();
            let collider = colliders.insert_with_parent(collider, handle, bodies);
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
            let collider = colliders.insert_with_parent(collider, handle, bodies);
            all_shoulders.push(collider);
            attached.push(collider);
        }
        parts.push(attached);
        part_frames.push(frames);
    }
    Built {
        links,
        parts,
        part_frames,
        origin,
        treads,
        shoulders: all_shoulders,
    }
}

/// The bumper shell's copy on the chassis, where the shell does not cover the
/// whole circle, and what the two cover.
fn copy_shell(
    model: &Model,
    bumper_link: usize,
    built: &mut Built,
    bodies: &mut RigidBodySet,
    colliders: &mut ColliderSet,
) -> Coverage {
    let Built {
        links,
        parts,
        part_frames,
        origin,
        ..
    } = built;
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
        let handle = colliders.insert_with_parent(copy, links[0], bodies);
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
    coverage
}

/// The model's joints, their handles in model order, and their end stops.
fn add_joints(
    model: &Model,
    links: &[RigidBodyHandle],
    bodies: &RigidBodySet,
    levers: &[Option<f64>],
) -> (MultibodyJointSet, Vec<MultibodyJointHandle>, Vec<Stop>) {
    // Every joint becomes a multibody joint whose frame has its X axis
    // along the model axis, so the free coordinate is LinX or AngX.
    let mut multibody_joints = MultibodyJointSet::new();
    let mut handles = Vec::new();
    let mut stops = Vec::new();
    for (joint, &lever) in model.joints.iter().zip(levers) {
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
        // A loaded stop lies a backstop past the joint's limit.
        let limits = joint.limits.map(|mut limits| {
            if let Some(lever) = lever {
                let past = if joint.spring_reference < 0.0 { 1 } else { 0 };
                let backstop = LOADED_STOP_BACKSTOP / lever;
                limits[past] += if past == 1 { backstop } else { -backstop };
            }
            limits
        });
        if let Some(limits) = limits {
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
        if let Some(limits) = limits {
            stops.push(Stop {
                joint: handle,
                axis: free_axis(joint.kind),
                limits,
            });
        }
    }
    (multibody_joints, handles, stops)
}

/// For each joint that rests on a loaded stop, the height of its wheel for
/// each unit of its coordinate (1 for a slide, and for any other sliding
/// joint); none for every other joint.
fn stop_levers(model: &Model) -> Vec<Option<f64>> {
    let travel = model.travel();
    let levers = model.joints.iter().map(|joint| {
        let lever = match joint.name.as_str() {
            "suspension_left" => travel[0].lever(),
            "suspension_right" => travel[1].lever(),
            _ if joint.kind == JointKind::Prismatic => 1.0,
            _ => return None,
        };
        loaded_stop(joint).then_some(lever)
    });
    levers.collect()
}

/// Whether the spring pushes the joint away from a stop it has in the model
/// pose, so that only a load holds it there.
fn loaded_stop(joint: &crate::description::Joint) -> bool {
    let [lo, hi] = joint.limits.unwrap_or([-1.0, 1.0]);
    joint.spring_stiffness > 0.0
        && ((hi == 0.0 && joint.spring_reference < 0.0)
            || (lo == 0.0 && joint.spring_reference > 0.0))
}

/// Springs, damping and dry friction of the joints; returns the springs that
/// press on a stop.
fn tune_joints(
    model: &Model,
    handles: &[MultibodyJointHandle],
    levers: &[Option<f64>],
    multibody_joints: &mut MultibodyJointSet,
) -> Vec<Preload> {
    // Joint springs, damping and dry friction, once every joint is in
    // place and the coordinate layout is final. Rapier gives angular
    // coordinates a default damping; the model's values replace it, and
    // the free root keeps none, so the chassis moves only under contact
    // and gravity.
    if let Some((multibody, _)) = handles.first().and_then(|h| multibody_joints.get_mut(*h)) {
        multibody.damping_mut().fill(0.0);
    }
    let mut preloads = Vec::new();
    for ((joint, handle), &lever) in model.joints.iter().zip(handles).zip(levers) {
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
            if lever.is_some()
                || (stop[1] == 0.0 && reference > 0.0)
                || (stop[0] == 0.0 && reference < 0.0)
            {
                preloads.push(Preload {
                    joint: *handle,
                    axis,
                    stiffness: joint.spring_stiffness,
                    reference,
                    loaded: lever,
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
    preloads
}
