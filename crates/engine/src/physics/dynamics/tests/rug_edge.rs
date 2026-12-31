// SPDX-License-Identifier: Apache-2.0
// A rug's edge, test only, a child module `rug_edge` of `dynamics`: the edge
// as mesh triangles (`prism`), and a rig of one drive wheel alone (`wheel`):
// the engine's tread, shoulders and side rule, its `Hooks` (the rug's own
// friction as a floor region, see `Hooks::grip`), its fresh-contact
// dispatcher and integration settings, on an axle that carries a vertical
// load and is driven by a motor over the edge.
use super::*;

/// Triangles of a closed prism wound outwards: the convex polygon `profile`
/// in the plane of `u` (across the edge) and z, swept along `v` from `v[0]`
/// to `v[1]`, in a frame turned by `yaw` about +Z through `c`.
pub(crate) fn prism(
    rows: &mut Vec<[f64; 9]>,
    c: [f64; 2],
    yaw: f64,
    profile: &[[f64; 2]],
    v: [f64; 2],
) {
    let (s, k) = yaw.sin_cos();
    let at = |[u, z]: [f64; 2], v: f64| Vector::new(c[0] + u * k - v * s, c[1] + u * s + v * k, z);
    let n = profile.len();
    let mid = profile.iter().fold([0.0; 2], |a, p| {
        [a[0] + p[0] / n as f64, a[1] + p[1] / n as f64]
    });
    let centre = at(mid, (v[0] + v[1]) / 2.0);
    let mut push = |a: Vector, b: Vector, d: Vector| {
        let normal = (b - a).cross(d - a);
        let (b, d) = if normal.dot((a + b + d) / 3.0 - centre) < 0.0 {
            (d, b)
        } else {
            (b, d)
        };
        rows.push([a.x, a.y, a.z, b.x, b.y, b.z, d.x, d.y, d.z]);
    };
    for i in 0..n {
        let (p, q) = (profile[i], profile[(i + 1) % n]);
        push(at(p, v[0]), at(q, v[0]), at(q, v[1]));
        push(at(p, v[0]), at(q, v[1]), at(p, v[1]));
    }
    for i in 1..n - 1 {
        push(
            at(profile[0], v[0]),
            at(profile[i], v[0]),
            at(profile[i + 1], v[0]),
        );
        push(
            at(profile[0], v[1]),
            at(profile[i], v[1]),
            at(profile[i + 1], v[1]),
        );
    }
}

/// A rug's cross-section, `u` from its edge inwards: `height` thick, `width`
/// wide, its top corner at the edge rounded with `radius` (zero: square).
pub(crate) fn rug_profile(height: f64, width: f64, radius: f64) -> Vec<[f64; 2]> {
    let mut p = vec![[0.0, 0.0], [width, 0.0], [width, height]];
    if radius > 0.0 {
        let steps = 8;
        for i in 0..=steps {
            let a = FRAC_PI_2 + FRAC_PI_2 * i as f64 / steps as f64;
            p.push([
                radius + radius * a.cos(),
                height - radius + radius * a.sin(),
            ]);
        }
    } else {
        p.push([0.0, height]);
    }
    p
}

/// One drive wheel alone, driven by the model's motor under the bench's PI
/// on its rim speed.
#[derive(Clone, Copy)]
struct Part {
    radius: f64,
    width: f64,
    mu: f64,
    /// Vertical load, N: carriage and wheel weigh this much together.
    load: f64,
    /// The wheel's own mass, kg, and inertia about its axle, kg·m².
    mass: f64,
    spin_inertia: f64,
    /// Rotor inertia seen through the gearbox, kg·m².
    rotor: f64,
    /// Motor: stall torque, N·m; slope, N·m·s/rad; gear friction, N·m.
    motor: [f64; 3],
}

/// The wheel, heading +X with its axle along +Y, starting at rest at
/// `start` m along +X from the edge's line through the origin, square on to
/// that edge; the floor at z = 0, the rug's `profile` on it. The wheel turns
/// on its axle in a carriage that slides up and down on a slider that runs
/// along +X: a multibody on a fixed root, as the engine's robot is a
/// multibody, with its contacts solved the engine's way. The floor's friction
/// is `floor_mu`, the rug's (top and risers) `rug_mu` when given, as a floor
/// region (see [`Dynamics::set_floor_regions`]). Runs `seconds` and returns
/// every step's centre: across the edge (from the edge, m) and height.
#[allow(clippy::too_many_arguments)]
fn wheel(
    part: Part,
    profile: &[[f64; 2]],
    floor_mu: f64,
    rug_mu: Option<f64>,
    speed: f64,
    start: f64,
    seconds: f64,
) -> Vec<[f64; 2]> {
    let mut params = IntegrationParameters::default();
    // As `Dynamics::new`.
    params.dt = DT;
    params.contact_recycling = false;
    params.contact_clustering = false;
    params.max_ccd_substeps = 0;
    params.num_internal_pgs_iterations = 2;
    let mut bodies = RigidBodySet::new();
    let mut colliders = ColliderSet::new();
    let mut rows = Vec::new();
    prism(
        &mut rows,
        [0.0, 0.0],
        0.0,
        &[[-5.0, -0.2], [5.0, -0.2], [5.0, 0.0], [-5.0, 0.0]],
        [-5.0, 5.0],
    );
    let floor_triangles = rows.len() as u32;
    prism(&mut rows, [0.0, 0.0], 0.0, profile, [-5.0, 5.0]);
    let floor = colliders.insert(
        ColliderBuilder::new(crate::scene::mesh::tests::patch(&rows))
            .friction(floor_mu)
            .friction_combine_rule(CoefficientCombineRule::Min)
            .collision_groups(SCENE)
            .build(),
    );
    let centre = Vector::new(start, 0.0, part.radius - 0.0002);
    let ground = bodies.insert(RigidBodyBuilder::fixed().build());
    let dynamic = |mass: f64, inertia: Vector| {
        RigidBodyBuilder::dynamic()
            .translation(centre)
            .additional_mass_properties(MassProperties::with_principal_inertia_frame(
                Vector::ZERO,
                mass,
                inertia,
                Rotation::IDENTITY,
            ))
            .can_sleep(false)
            .build()
    };
    let slider = bodies.insert(dynamic(1e-3, Vector::splat(1e-7)));
    let carriage = bodies.insert(dynamic(
        part.load / GRAVITY - part.mass,
        Vector::splat(1e-6),
    ));
    let body = bodies.insert(dynamic(
        part.mass,
        Vector::new(part.spin_inertia, part.spin_inertia, part.spin_inertia),
    ));
    let mut multibody_joints = MultibodyJointSet::new();
    let mut joint = |parent: RigidBodyHandle,
                     child: RigidBodyHandle,
                     axis: Vector,
                     locked: JointAxesMask,
                     at: Vector| {
        let frame = Pose::from_parts(at, Rotation::from_rotation_arc(Vector::X, axis));
        let built = GenericJointBuilder::new(locked)
            .local_frame1(bodies[parent].position().inv_mul(&frame))
            .local_frame2(bodies[child].position().inv_mul(&frame))
            .contacts_enabled(false)
            .build();
        multibody_joints
            .insert(parent, child, built, true)
            .expect("a tree")
    };
    joint(
        ground,
        slider,
        Vector::X,
        JointAxesMask::LOCKED_PRISMATIC_AXES,
        centre,
    );
    joint(
        slider,
        carriage,
        Vector::Z,
        JointAxesMask::LOCKED_PRISMATIC_AXES,
        centre,
    );
    let axle = joint(
        carriage,
        body,
        Vector::Y,
        JointAxesMask::LOCKED_REVOLUTE_AXES,
        centre,
    );
    {
        let (multibody, id) = multibody_joints.get_mut(axle).unwrap();
        let dof = multibody.link(id).unwrap().assembly_id();
        multibody.damping_mut().fill(0.0);
        multibody.frictions_mut()[dof] = part.motor[2];
        multibody.armature_mut()[dof] = part.rotor;
    }
    // Parry cylinders run along Y: the axle. As `Dynamics::new`: the tread
    // with the side rule, the shoulders with the pair filter, and with a
    // floor region in the contact hook as well (`set_floor_regions`).
    let common = |b: ColliderBuilder| {
        b.density(0.0)
            .friction(part.mu)
            .friction_combine_rule(CoefficientCombineRule::Min)
            .collision_groups(ROBOT)
    };
    let tread = colliders.insert_with_parent(
        common(ColliderBuilder::cylinder(
            part.width.min(TREAD) / 2.0,
            part.radius,
        ))
        .active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS)
        .build(),
        body,
        &mut bodies,
    );
    let shoulder = colliders.insert_with_parent(
        common(ColliderBuilder::cylinder(
            part.width / 2.0,
            part.radius - SHOULDER,
        ))
        .active_hooks(if rug_mu.is_some() {
            ActiveHooks::FILTER_CONTACT_PAIRS | ActiveHooks::MODIFY_SOLVER_CONTACTS
        } else {
            ActiveHooks::FILTER_CONTACT_PAIRS
        })
        .build(),
        body,
        &mut bodies,
    );
    let hooks = Hooks {
        coverage: Coverage {
            front: ColliderHandle::invalid(),
            rear: ColliderHandle::invalid(),
            half: PI,
            turn: Rotation::IDENTITY,
        },
        treads: vec![tread],
        shoulders: vec![shoulder],
        reach: part.radius.hypot(part.width / 2.0) + 0.005,
        surface: None,
        shift: 0.0,
        regions: rug_mu.map(|mu| FloorRegions {
            floor,
            friction: (floor_triangles..rows.len() as u32)
                .map(|t| (t, mu))
                .collect(),
        }),
    };
    let mut pipeline = PhysicsPipeline::new();
    let mut islands = IslandManager::new();
    let mut broad_phase = DefaultBroadPhase::new();
    let mut narrow_phase =
        NarrowPhase::with_query_dispatcher(RobotContacts.chain(DefaultQueryDispatcher));
    let mut impulse_joints = ImpulseJointSet::new();
    let mut soft_bodies = SoftBodySet::new();
    let mut ccd = CCDSolver::new();
    let mut trace = Vec::new();
    let mut integ = 0.0;
    let speed_of = |mj: &MultibodyJointSet, h: MultibodyJointHandle| {
        let (multibody, id) = mj.get(h).unwrap();
        multibody.joint_velocity(multibody.link(id).unwrap())[0]
    };
    for _ in 0..(seconds / DT).round() as usize {
        let w = speed_of(&multibody_joints, axle);
        // The bench's PI on the rim speed; the motor's line as `step`
        // sets it; the gear friction is the joint's.
        let err = speed - w * part.radius;
        integ = (integ + 0.03 * err).clamp(-1.0, 1.0);
        let duty = (integ + 0.8 * err).clamp(-1.0, 1.0);
        let [stall, slope, _] = part.motor;
        let (multibody, id) = multibody_joints.get_mut(axle).unwrap();
        let joint = &mut multibody.link_mut(id).unwrap().joint.data;
        joint.set_motor_model(JointAxis::AngX, MotorModel::ForceBased);
        joint.set_motor_velocity(JointAxis::AngX, duty * stall / slope, slope);
        joint.set_motor_max_force(JointAxis::AngX, Real::MAX);
        pipeline.step(
            Vector::new(0.0, 0.0, -GRAVITY),
            &params,
            &mut islands,
            &mut broad_phase,
            &mut narrow_phase,
            &mut bodies,
            &mut colliders,
            &mut impulse_joints,
            &mut multibody_joints,
            &mut soft_bodies,
            &mut ccd,
            &hooks,
            &(),
        );
        let at = bodies[body].translation();
        trace.push([at.x, at.z]);
    }
    trace
}

/// The S50's drive wheel as the model gives it, and the load it carries
/// standing on a flat floor (read from a settled robot).
fn s50_tyre() -> Part {
    let model = Model::parse(include_str!("../../../../../../robots/s50/robot.sdf")).unwrap();
    let mut d = Dynamics::new(&model, 0.70);
    for _ in 0..800 {
        d.step([0.0; 2]);
    }
    let s = *d.state();
    let link = model.links.iter().find(|l| l.name == "wheel_left").unwrap();
    let c = &link.collisions[0];
    let Shape::Cylinder { radius, length } = c.shape else {
        panic!("wheel_left")
    };
    let drive = model
        .joints
        .iter()
        .find(|j| j.name == "drive_left")
        .unwrap();
    Part {
        radius,
        width: length,
        mu: c.mu,
        load: (s.wheels[0].load + s.wheels[1].load) / 2.0,
        mass: link.mass,
        spin_inertia: link.inertia[1],
        rotor: drive.rotor_inertia,
        motor: [drive.effort.unwrap(), drive.damping, drive.friction],
    }
}

/// The drive wheel alone at 0.06 m/s, square on to a rigid 7 mm edge of
/// square corner on a floor of the model's first surface: does it get on
/// top within 6 s, the edge's friction the floor's or `rug`'s?
fn climbs(rug: Option<f64>) -> bool {
    let tyre = s50_tyre();
    let start = -(tyre.radius + 0.02);
    let trace = wheel(
        tyre,
        &rug_profile(0.007, 2.0, 0.0),
        first_surface(),
        rug,
        0.06,
        start,
        6.0,
    );
    trace
        .iter()
        .any(|&[u, z]| u > 0.03 && z > 0.007 + tyre.radius - SHOULDER - 0.004)
}

/// The S50 model's first named floor surface's static coefficient, the
/// floor's everywhere outside regions.
fn first_surface() -> f64 {
    let model = Model::parse(include_str!("../../../../../../robots/s50/robot.sdf")).unwrap();
    model.floor_friction[0].1[0]
}

#[test]
fn a_drive_wheel_held_at_a_rug_edge_climbs_when_the_rug_is_carpet() {
    // A 35 mm tyre on a 7 mm corner needs μ ≥ 0.75 to climb slowly; the
    // floor's laminate gives 0.70 and the model's low-pile carpet 0.88.
    let model = Model::parse(include_str!("../../../../../../robots/s50/robot.sdf")).unwrap();
    let carpet = model
        .floor_friction
        .iter()
        .find(|(name, _)| name == "low_pile_carpet")
        .expect("the model lists carpet")
        .1[0];
    assert!(
        first_surface() < 0.75 && carpet > 0.75,
        "{} {carpet}",
        first_surface()
    );
    assert!(!climbs(None), "held on the floor's own friction");
    assert!(
        !climbs(Some(first_surface())),
        "a region of the floor's own surface changes nothing"
    );
    assert!(climbs(Some(carpet)), "the carpet's grip takes it up");
}
