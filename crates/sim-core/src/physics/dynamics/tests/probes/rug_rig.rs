// SPDX-License-Identifier: Apache-2.0
// A rug's edge, test only, a child module `rug_rig` of `dynamics`: the edge
// as mesh triangles (`prism`), and a rig of one rolling part alone
// (`wheel`): the engine's tread, shoulders and side rule, its `Hooks` (the
// rug's own friction as a floor region, see `Hooks::grip`), its
// fresh-contact dispatcher and integration settings, on an axle that
// carries a vertical load and is pushed (a castor roller) or driven by a
// motor (a drive wheel) over the edge. Ignored tests `wheel_rig`,
// `friction_rig` and `held_contacts` measure; the others check the floor
// regions on it.
use super::*;

/// Triangles of a closed prism wound outwards: the convex polygon `profile`
/// in the plane of `u` (across the edge) and z, swept along `v` from `v[0]`
/// to `v[1]`, in a frame turned by `yaw` about +Z through `c`.
pub(crate) fn prism(rows: &mut Vec<[f64; 9]>, c: [f64; 2], yaw: f64, profile: &[[f64; 2]], v: [f64; 2]) {
    let (s, k) = yaw.sin_cos();
    let at = |[u, z]: [f64; 2], v: f64| Vector::new(c[0] + u * k - v * s, c[1] + u * s + v * k, z);
    let n = profile.len();
    let mid = profile.iter().fold([0.0; 2], |a, p| [a[0] + p[0] / n as f64, a[1] + p[1] / n as f64]);
    let centre = at(mid, (v[0] + v[1]) / 2.0);
    let mut push = |a: Vector, b: Vector, d: Vector| {
        let normal = (b - a).cross(d - a);
        let (b, d) = if normal.dot((a + b + d) / 3.0 - centre) < 0.0 { (d, b) } else { (b, d) };
        rows.push([a.x, a.y, a.z, b.x, b.y, b.z, d.x, d.y, d.z]);
    };
    for i in 0..n {
        let (p, q) = (profile[i], profile[(i + 1) % n]);
        push(at(p, v[0]), at(q, v[0]), at(q, v[1]));
        push(at(p, v[0]), at(q, v[1]), at(p, v[1]));
    }
    for i in 1..n - 1 {
        push(at(profile[0], v[0]), at(profile[i], v[0]), at(profile[i + 1], v[0]));
        push(at(profile[0], v[1]), at(profile[i], v[1]), at(profile[i + 1], v[1]));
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
            p.push([radius + radius * a.cos(), height - radius + radius * a.sin()]);
        }
    } else {
        p.push([0.0, height]);
    }
    p
}

/// One rolling part alone. `push`: pushed along its heading at `speed`
/// with at most `limit` N (a castor roller); otherwise driven by the
/// model's motor under the bench's PI on its rim speed (a drive wheel).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Part {
    pub radius: f64,
    pub width: f64,
    pub mu: f64,
    /// Vertical load, N: carriage and part weigh this much together.
    pub load: f64,
    /// The part's own mass, kg, and inertia about its axle, kg·m².
    pub mass: f64,
    pub spin_inertia: f64,
    /// Rotor inertia seen through the gearbox, kg·m² (a drive wheel).
    pub rotor: f64,
    pub push: bool,
    pub limit: f64,
    /// Motor: stall torque, N·m; slope, N·m·s/rad; gear friction, N·m.
    pub motor: [f64; 3],
}

pub(crate) struct Run {
    /// Every step: time, centre along the heading and across the edge
    /// (from the edge, m), centre height, forward speed, rim speed, push
    /// force or motor torque, horizontal and vertical force of the edge's
    /// faces on the part (the rug's riser and corner: normals more than
    /// 18° from vertical, or points between the floor and the rug's top).
    pub trace: Vec<[f64; 9]>,
    /// The part's contacts after the last step: collider, triangle (rug or
    /// floor), normal on the part, friction, and each point's place, normal
    /// impulse and tangent impulse per step.
    pub last: String,
}

/// The part, heading +X with its axle along +Y, starting at rest at
/// `start` m along +X from the edge's line through the origin; the rug's
/// edge normal at `angle` from the heading; the floor at z = 0, the rug's
/// `profile` on it. The part turns on its axle in a carriage that slides
/// up and down on a slider that runs along +X: a multibody on a fixed
/// root, as the engine's robot is a multibody, with its contacts solved
/// the engine's way. The floor's friction is `floor_mu`, the rug's (top
/// and risers) `rug_mu` when given, as a floor region (see
/// [`Dynamics::set_floor_regions`]). Runs `seconds`. With `lateral` the
/// part may slide across its heading too.
#[allow(clippy::too_many_arguments)]
pub(crate) fn wheel(part: Part, angle: f64, profile: &[[f64; 2]], floor_mu: f64, rug_mu: Option<f64>, lateral: bool, speed: f64, start: f64, seconds: f64) -> Run {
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
    prism(&mut rows, [0.0, 0.0], angle, &[[-5.0, -0.2], [5.0, -0.2], [5.0, 0.0], [-5.0, 0.0]], [-5.0, 5.0]);
    let floor_triangles = rows.len() as u32;
    prism(&mut rows, [0.0, 0.0], angle, profile, [-5.0, 5.0]);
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
            .additional_mass_properties(MassProperties::with_principal_inertia_frame(Vector::ZERO, mass, inertia, Rotation::IDENTITY))
            .can_sleep(false)
            .build()
    };
    let slider = bodies.insert(dynamic(1e-3, Vector::splat(1e-7)));
    let carriage = bodies.insert(dynamic(part.load / GRAVITY - part.mass, Vector::splat(1e-6)));
    let body = bodies.insert(dynamic(part.mass, Vector::new(part.spin_inertia, part.spin_inertia, part.spin_inertia)));
    let mut multibody_joints = MultibodyJointSet::new();
    let mut joint = |parent: RigidBodyHandle, child: RigidBodyHandle, axis: Vector, locked: JointAxesMask, at: Vector| {
        let frame = Pose::from_parts(at, Rotation::from_rotation_arc(Vector::X, axis));
        let built = GenericJointBuilder::new(locked)
            .local_frame1(bodies[parent].position().inv_mul(&frame))
            .local_frame2(bodies[child].position().inv_mul(&frame))
            .contacts_enabled(false)
            .build();
        multibody_joints.insert(parent, child, built, true).expect("a tree")
    };
    // With `lateral` the slider runs across the heading as well: the part
    // is held sideways only by its own contacts.
    let slide = if lateral { JointAxesMask::LIN_Z | JointAxesMask::ANG_AXES } else { JointAxesMask::LOCKED_PRISMATIC_AXES };
    let run_x = joint(ground, slider, Vector::X, slide, centre);
    joint(slider, carriage, Vector::Z, JointAxesMask::LOCKED_PRISMATIC_AXES, centre);
    let axle = joint(carriage, body, Vector::Y, JointAxesMask::LOCKED_REVOLUTE_AXES, centre);
    {
        let (multibody, id) = multibody_joints.get_mut(axle).unwrap();
        let dof = multibody.link(id).unwrap().assembly_id();
        multibody.damping_mut().fill(0.0);
        if !part.push {
            multibody.frictions_mut()[dof] = part.motor[2];
            multibody.armature_mut()[dof] = part.rotor;
        }
    }
    // Parry cylinders run along Y: the axle. As `Dynamics::new`: the tread
    // with the side rule, the shoulders with the pair filter, and with a
    // floor region in the contact hook as well (`set_floor_regions`).
    let common = |b: ColliderBuilder| {
        b.density(0.0).friction(part.mu).friction_combine_rule(CoefficientCombineRule::Min).collision_groups(ROBOT)
    };
    let tread = colliders.insert_with_parent(
        common(ColliderBuilder::cylinder(part.width.min(TREAD) / 2.0, part.radius))
            .active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS)
            .build(),
        body,
        &mut bodies,
    );
    let shoulder = colliders.insert_with_parent(
        common(ColliderBuilder::cylinder(part.width / 2.0, part.radius - SHOULDER))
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
        coverage: Coverage { front: ColliderHandle::invalid(), rear: ColliderHandle::invalid(), half: PI, turn: Rotation::IDENTITY },
        treads: vec![tread],
        shoulders: vec![shoulder],
        reach: part.radius.hypot(part.width / 2.0) + 0.005,
        surface: None,
        shift: 0.0,
        regions: rug_mu.map(|mu| FloorRegions { floor, friction: (floor_triangles..rows.len() as u32).map(|t| (t, mu)).collect() }),
    };
    let mut pipeline = PhysicsPipeline::new();
    let mut islands = IslandManager::new();
    let mut broad_phase = DefaultBroadPhase::new();
    let mut narrow_phase = NarrowPhase::with_query_dispatcher(FreshContacts.chain(DefaultQueryDispatcher));
    let mut impulse_joints = ImpulseJointSet::new();
    let mut soft_bodies = SoftBodySet::new();
    let mut ccd = CCDSolver::new();
    let cs = angle.cos();
    let mut trace = Vec::new();
    let mut integ = 0.0;
    let rug_top = profile.iter().map(|p| p[1]).fold(0.0, f64::max);
    // A stiff velocity coupling, N·s/m, capped at the limit: the castor
    // is pushed by a robot of some 3.5 kg.
    let coupling = 1e3;
    let speed_of = |mj: &MultibodyJointSet, h: MultibodyJointHandle| {
        let (multibody, id) = mj.get(h).unwrap();
        multibody.joint_velocity(multibody.link(id).unwrap())[0]
    };
    for step in 0..(seconds / DT).round() as usize {
        let (v, w) = (speed_of(&multibody_joints, run_x), speed_of(&multibody_joints, axle));
        let effort = if part.push {
            let (multibody, id) = multibody_joints.get_mut(run_x).unwrap();
            let joint = &mut multibody.link_mut(id).unwrap().joint.data;
            joint.set_motor_model(JointAxis::LinX, MotorModel::ForceBased);
            joint.set_motor_velocity(JointAxis::LinX, speed, coupling);
            joint.set_motor_max_force(JointAxis::LinX, part.limit);
            (coupling * (speed - v)).clamp(-part.limit, part.limit)
        } else {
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
            duty * stall - slope * w
        };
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
        // The rug's faces on the part: risers and corners.
        let (mut fx, mut fz) = (0.0, 0.0);
        for &c in &[tread, shoulder] {
            let pose = *colliders[c].position();
            for pair in narrow_phase.contact_pairs_with(c) {
                let first = pair.collider1 == c;
                for m in pair.manifolds() {
                    if m.data.solver_contacts.is_empty() {
                        continue;
                    }
                    let normal = if first { -m.data.normal } else { m.data.normal };
                    for p in &m.points {
                        let at = pose.transform_point(if first { p.local_p1 } else { p.local_p2 });
                        let f = p.data.impulse.max(0.0) / DT;
                        if normal.z < 0.95 || (at.z > 0.0005 && at.z < rug_top - 0.0005) {
                            fx += f * normal.x;
                            fz += f * normal.z;
                        }
                    }
                }
            }
        }
        let b = &bodies[body];
        let x = b.translation().x;
        let across = if lateral { b.translation().y * angle.sin() } else { 0.0 };
        trace.push([
            (step + 1) as f64 * DT,
            x,
            x * cs + across,
            b.translation().z,
            speed_of(&multibody_joints, run_x),
            speed_of(&multibody_joints, axle) * part.radius,
            effort,
            fx,
            fz,
        ]);
    }
    let mut last = String::new();
    for (name, c) in [("tread", tread), ("shoulder", shoulder)] {
        let pose = *colliders[c].position();
        for pair in narrow_phase.contact_pairs_with(c) {
            let first = pair.collider1 == c;
            for m in pair.manifolds() {
                if m.data.solver_contacts.is_empty() {
                    continue;
                }
                let sub = if first { m.subshape2 } else { m.subshape1 };
                let normal = if first { -m.data.normal } else { m.data.normal };
                last.push_str(&format!(
                    "{name} triangle {sub} ({}) n ({:.3}, {:.3}, {:.3}) mu {:.2}\n",
                    if sub >= floor_triangles { "rug" } else { "floor" },
                    normal.x,
                    normal.y,
                    normal.z,
                    m.data.friction
                ));
                for p in &m.points {
                    let at = pose.transform_point(if first { p.local_p1 } else { p.local_p2 });
                    last.push_str(&format!(
                        "    at ({:.4}, {:.4}, {:.4}) dist {:.5} normal {:.3} N tangent {:?} N\n",
                        at.x,
                        at.y,
                        at.z,
                        p.dist,
                        p.data.impulse / DT,
                        p.data.tangent_impulse.map(|t| (t / DT * 1e3).round() / 1e3)
                    ));
                }
            }
        }
    }
    Run { trace, last }
}

/// The S50's castor roller and drive wheel as the model gives them, and the
/// loads they carry standing on a flat floor (read from a settled robot).
pub(crate) fn s50_parts() -> (Part, Part) {
    let model = Model::parse(include_str!("../../../../../../../robots/s50/robot.sdf")).unwrap();
    let mut d = Dynamics::new(&model, 0.70);
    for _ in 0..800 {
        d.step([0.0; 2]);
    }
    let s = *d.state();
    let cyl = |link: &str| {
        let l = model.links.iter().find(|l| l.name == link).unwrap();
        let c = &l.collisions[0];
        let Shape::Cylinder { radius, length } = c.shape else { panic!("{link}") };
        (radius, length, c.mu, l.inertia[1])
    };
    let drive = model.joints.iter().find(|j| j.name == "drive_left").unwrap();
    let (r, w, mu, iyy) = cyl("caster_wheel");
    let mass = |link: &str| model.links.iter().find(|l| l.name == link).unwrap().mass;
    let roller = Part {
        radius: r,
        width: w,
        mu,
        load: s.caster_load,
        mass: mass("caster_wheel"),
        spin_inertia: iyy,
        rotor: 0.0,
        push: true,
        limit: 2.0 * drive.effort.unwrap() / cyl("wheel_left").0,
        motor: [0.0; 3],
    };
    let (r, w, mu, iyy) = cyl("wheel_left");
    let tyre = Part {
        radius: r,
        width: w,
        mu,
        load: (s.wheels[0].load + s.wheels[1].load) / 2.0,
        mass: mass("wheel_left"),
        spin_inertia: iyy,
        rotor: drive.rotor_inertia,
        push: false,
        limit: 0.0,
        motor: [drive.effort.unwrap(), drive.damping, drive.friction],
    };
    (roller, tyre)
}

#[test]
#[ignore = "rug experiment: writes the cases to the directory named by SWEEPERSIM_RUG_PROBE"]
fn wheel_rig() {
    let dir = std::path::PathBuf::from(std::env::var_os("SWEEPERSIM_RUG_PROBE").expect("SWEEPERSIM_RUG_PROBE"));
    std::fs::create_dir_all(dir.join("wheel")).unwrap();
    let (roller, tyre) = s50_parts();
    let mut summary = format!(
        "# roller r {} w {} mu {} load {:.3} N push limit {:.2} N; tyre r {} w {} mu {} load {:.3} N inertia {} rotor {} motor {:?}\n",
        roller.radius, roller.width, roller.mu, roller.load, roller.limit, tyre.radius, tyre.width, tyre.mu, tyre.load, tyre.spin_inertia, tyre.rotor, tyre.motor
    );
    summary.push_str("part,setting,angle_deg,speed,passed,t_contact,t_climb,peak_effort,peak_edge_fx,peak_edge_fz,on_rug_mm,lowest_mm,end_u_mm\n");
    let h = 0.007;
    let settings: Vec<(&str, f64)> = vec![("rigid", 0.0), ("rigid-round", h / 2.0)];
    let mut cases = Vec::new();
    for (name, part) in [("roller", roller), ("tyre", tyre)] {
        for &(setting, radius) in &settings {
            for angle in [0.0, 20.0, 45.0, 70.0, 80.0, 85.0] {
                for speed in [0.06, 0.30] {
                    cases.push((name, part, setting, radius, angle, speed));
                }
            }
        }
    }
    let results: Vec<String> = std::thread::scope(|scope| {
        let handles: Vec<_> = cases
            .chunks(cases.len().div_ceil(4))
            .map(|chunk| {
                let dir = &dir;
                scope.spawn(move || {
                    chunk
                        .iter()
                        .map(|&(name, part, setting, radius, angle, speed)| {
                            let (line, csv) = rig_case(part, h, radius, None, false, angle, speed, (0.0, 40.0));
                            std::fs::write(dir.join("wheel").join(format!("{name}-{setting}-a{angle}-v{speed}.csv")), csv).unwrap();
                            format!("{name},{setting},{angle},{speed},{line}\n")
                        })
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        handles.into_iter().flat_map(|h| h.join().unwrap()).collect()
    });
    for r in results {
        summary.push_str(&r);
    }
    std::fs::write(dir.join("wheel-summary.csv"), summary).unwrap();
}

/// One rig run: the part from 20 mm before a rug `h` m thick (top corner
/// radius `radius`) at `angle`° to its edge, at `speed`, for long enough to
/// cross it (within `span` s). The summary's numbers after the case's
/// own columns, and the trace at 100 Hz.
#[allow(clippy::too_many_arguments)]
fn rig_case(part: Part, h: f64, radius: f64, rug_mu: Option<f64>, lateral: bool, angle: f64, speed: f64, span: (f64, f64)) -> (String, String) {
    let theta = f64::to_radians(angle);
    let cs = theta.cos();
    // The part's nearest point 20 mm from the edge's line.
    let reach = part.radius * cs + part.width / 2.0 * theta.sin() + 0.02;
    let start = -reach / cs;
    let seconds = (-start + 0.06 / cs) / speed + 4.0;
    let profile = rug_profile(h, 2.0, radius);
    let run = wheel(part, theta, &profile, 0.70, rug_mu, lateral, speed, start, seconds.clamp(span.0, span.1));
    let t = &run.trace;
    let first = t.iter().find(|r| r[7].abs() + r[8].abs() > 0.01).map(|r| r[0]);
    // On top: centre 30 mm past the edge along the normal and
    // within 1 mm of its height on the rug.
    let on_top = |r: &[f64; 9]| r[2] > 0.03 && r[3] > h + part.radius - SHOULDER - 0.004;
    let climbed = t.iter().find(|r| on_top(r)).map(|r| r[0]);
    let last = t.last().unwrap();
    // How far below the rug's top plus the radius the centre ends, mm.
    let below = if climbed.is_some() { (h + part.radius - last[3]) * 1e3 } else { f64::NAN };
    let lowest = t.iter().map(|r| r[3] - part.radius).fold(f64::MAX, f64::min) * 1e3;
    let csv: String = std::iter::once(String::from("t,x,u,z,v,rim,effort,edge_fx,edge_fz\n"))
        .chain(t.iter().step_by(4).map(|r| {
            format!(
                "{:.4},{:.5},{:.5},{:.6},{:.4},{:.4},{:.4},{:.3},{:.3}\n",
                r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8]
            )
        }))
        .collect();
    let line = format!(
        "{},{},{},{:.2},{:.2},{:.2},{:.3},{:.3},{:.1}",
        u8::from(climbed.is_some()),
        first.map_or(String::from("-"), |t| format!("{t:.4}")),
        match (first, climbed) {
            (Some(a), Some(b)) => format!("{:.4}", b - a),
            _ => String::from("-"),
        },
        t.iter().map(|r| r[6].abs()).fold(0.0, f64::max),
        t.iter().map(|r| r[7].abs()).fold(0.0, f64::max),
        t.iter().map(|r| r[8].abs()).fold(0.0, f64::max),
        below,
        lowest,
        last[2] * 1e3
    );
    (line, csv)
}

#[test]
#[ignore = "rug experiment: prints the drive wheel's contacts held at a step"]
fn held_contacts() {
    let (_, tyre) = s50_parts();
    for (angle, mu, lateral) in [(0.0, 0.74, false), (20.0, 1.0, false), (45.0, 1.0, false), (20.0, 1.0, true), (45.0, 1.0, true)] {
        let theta = f64::to_radians(angle);
        let start = -(tyre.radius * theta.cos() + tyre.width / 2.0 * theta.sin() + 0.02) / theta.cos();
        let run = wheel(tyre, theta, &rug_profile(0.007, 2.0, 0.0), 0.70, Some(mu), lateral, 0.06, start, 5.0);
        let r = run.trace.last().unwrap();
        println!("angle {angle} mu {mu} lateral {lateral}: u {:.2} mm z {:.3} mm rim {:.3} effort {:.3}\n{}", r[2] * 1e3, r[3] * 1e3, r[5], r[6], run.last);
    }
}

#[test]
#[ignore = "rug experiment: writes the cases to the directory named by SWEEPERSIM_RUG_PROBE"]
fn friction_rig() {
    // The drive wheel at 0.06 m/s against a solid step on a floor of 0.70,
    // the step (top and riser) of its own friction.
    let dir = std::path::PathBuf::from(std::env::var_os("SWEEPERSIM_RUG_PROBE").expect("SWEEPERSIM_RUG_PROBE"));
    std::fs::create_dir_all(dir.join("friction")).unwrap();
    let (_, tyre) = s50_parts();
    let mut cases = Vec::new();
    for h in [0.007, 0.009, 0.011] {
        for angle in [0.0, 20.0, 45.0] {
            for mu in [0.70, 0.72, 0.74, 0.75, 0.76, 0.78, 0.80, 0.85, 0.88, 0.90, 0.92, 0.95, 1.00] {
                for lateral in [false, true] {
                    // Square on, nothing pushes the part sideways.
                    if !(lateral && angle == 0.0) {
                        cases.push((h, angle, mu, lateral));
                    }
                }
            }
        }
    }
    let results: Vec<String> = std::thread::scope(|scope| {
        let handles: Vec<_> = cases
            .chunks(cases.len().div_ceil(4))
            .map(|chunk| {
                let dir = &dir;
                scope.spawn(move || {
                    chunk
                        .iter()
                        .map(|&(h, angle, mu, lateral)| {
                            let (line, csv) = rig_case(tyre, h, 0.0, Some(mu), lateral, angle, 0.06, (20.0, 40.0));
                            let side = if lateral { "free" } else { "held" };
                            let name = format!("tyre-h{}-a{angle}-mu{mu:.2}-{side}", h * 1e3);
                            std::fs::write(dir.join("friction").join(format!("{name}.csv")), csv).unwrap();
                            format!("{},{angle},{mu:.2},{side},{line}\n", h * 1e3)
                        })
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        handles.into_iter().flat_map(|h| h.join().unwrap()).collect()
    });
    let mut summary = String::from("height_mm,angle_deg,rug_mu,sideways,passed,t_contact,t_climb,peak_effort,peak_edge_fx,peak_edge_fz,on_rug_mm,lowest_mm,end_u_mm\n");
    for r in results {
        summary.push_str(&r);
    }
    std::fs::write(dir.join("friction-summary.csv"), summary).unwrap();
}

/// The drive wheel alone at 0.06 m/s, square on to a rigid 7 mm edge of
/// square corner on a floor of the model's first surface: does it get on
/// top within 6 s, the edge's friction the floor's or `rug`'s?
fn climbs(rug: Option<f64>) -> bool {
    let (_, tyre) = s50_parts();
    let start = -(tyre.radius + 0.02);
    let run = wheel(tyre, 0.0, &rug_profile(0.007, 2.0, 0.0), first_surface(), rug, false, 0.06, start, 6.0);
    run.trace.iter().any(|r| r[2] > 0.03 && r[3] > 0.007 + tyre.radius - SHOULDER - 0.004)
}

/// The S50 model's first named floor surface's static coefficient, the
/// floor's everywhere outside regions.
fn first_surface() -> f64 {
    let model = Model::parse(include_str!("../../../../../../../robots/s50/robot.sdf")).unwrap();
    model.floor_friction[0].1[0]
}

#[test]
fn a_drive_wheel_held_at_a_rug_edge_climbs_when_the_rug_is_carpet() {
    // A 35 mm tyre on a 7 mm corner needs μ ≥ 0.75 to climb slowly; the
    // floor's laminate gives 0.70 and the model's low-pile carpet 0.88.
    let model = Model::parse(include_str!("../../../../../../../robots/s50/robot.sdf")).unwrap();
    let carpet = model.floor_friction.iter().find(|(name, _)| name == "low_pile_carpet").expect("the model lists carpet").1[0];
    assert!(first_surface() < 0.75 && carpet > 0.75, "{} {carpet}", first_surface());
    assert!(!climbs(None), "held on the floor's own friction");
    assert!(!climbs(Some(first_surface())), "a region of the floor's own surface changes nothing");
    assert!(climbs(Some(carpet)), "the carpet's grip takes it up");
}
