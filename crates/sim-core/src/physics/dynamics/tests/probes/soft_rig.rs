// SPDX-License-Identifier: Apache-2.0
//! A physical S50, no firmware. The short regression runs normally. To
//! measure, run the ignored survey with SWEEPERSIM_SOFT_RIG set to an output
//! directory. SWEEPERSIM_SOFT_THREADS selects concurrent independent cases.
//! SWEEPERSIM_SOFT_ONLY selects comma-separated synthetic case names.
use super::*;
use crate::physics::soft;
use std::io::{BufWriter, Write};
use std::path::Path;
use std::time::{Duration, Instant};

// Synthetic unmeasured shapes, padding and wall friction.
const BAG: &str = r#"<soft><sack center="0 0 0.25" size="1 1 0.64" floor="0" yaw="0"/></soft>"#;
const RIM: &str = r#"<soft><sack center="0 0 0.32" size="1.30 1.30 0.65" floor="0" yaw="0"/></soft>"#;
const LOWER_RIM: &str = r#"<soft><sack center="0 0 0.29" size="1.15 1.15 0.65" floor="0" yaw="0"/></soft>"#;
const SOFA: &str = r#"<soft><upholstery center="0 0 0.2" size="2 1 0.4" yaw="0" thickness="0.022"/></soft>"#;

struct Trial {
    name: String,
    material: Vec<soft::Spec>,
    walls: Vec<Block>,
    pose: [f64; 3],
    speed: f64,
    seconds: f64,
    retreat: f64,
}

fn synthetic(name: &str, speed: f64) -> Trial {
    let wall = |x, y, hx, hy| Block {
        center: [x, y, 0.4],
        half: [hx, hy, 0.4],
        yaw: 0.0,
        friction: 0.5,
    };
    let mut walls = Vec::new();
    let mut material = BAG;
    let mut run = 0.43;
    let pose = match name {
        "square" => [-0.80, 0., 0.],
        "oblique" => [-0.73, 0.29, 0.],
        "rim" => {
            material = RIM;
            [-0.78, 0., 0.]
        }
        "rim-low" => {
            material = LOWER_RIM;
            walls.push(wall(0.635, 0., 0.05, 2.));
            [-0.82, 0., 0.]
        }
        "wall" => {
            walls.push(wall(0.56, 0., 0.05, 2.));
            [-0.80, 0., 0.]
        }
        "corner" => {
            walls.push(wall(0.56, 0., 0.05, 2.));
            walls.push(wall(0., 0.56, 2., 0.05));
            [-0.57, -0.57, PI / 4.]
        }
        _ => {
            let end = name.ends_with("end");
            material = if name.starts_with("wood") {
                walls.push(wall(0., 0., 1., 0.5));
                ""
            } else {
                SOFA
            };
            run = 0.31;
            if end {
                [-1.36, 0., 0.]
            } else {
                [0., -0.86, FRAC_PI_2]
            }
        }
    };
    Trial {
        name: format!("{name}-{:02}", (speed * 100.).round() as u32),
        material: if material.is_empty() {
            Vec::new()
        } else {
            soft::parse(material).unwrap()
        },
        walls,
        pose,
        speed,
        seconds: run / speed + 0.36,
        retreat: 1.10,
    }
}

fn prepare(trial: &Trial, model: &Model) -> (Dynamics, usize) {
    let mut d = Dynamics::new(model, model.floor_friction[0].1[0]);
    let [x, y, yaw] = trial.pose;
    for &wall in &trial.walls {
        d.add_box(wall);
    }
    let count = trial.material.len();
    if count > 0 {
        d.set_soft(&trial.material, Pose::IDENTITY);
    }
    d.place(x, y, yaw);
    for _ in 0..400 {
        d.step([0.; 2]);
    }
    (d, count)
}

// The bench PI on each rim speed, with its integral initialized at the
// S50 motor line for steady rolling. Steering is differential drive.
fn drive(s: &State, (v, w): (f64, f64), integral: &mut [f64; 2]) -> [f64; 2] {
    let target = [v - 0.1195 * w, v + 0.1195 * w];
    std::array::from_fn(|i| {
        let err = target[i] - 0.035 * s.wheels[i].speed;
        integral[i] = (integral[i] + 0.03 * err).clamp(-1., 1.);
        (integral[i] + 0.8 * err).clamp(-1., 1.)
    })
}

fn model() -> Model {
    Model::parse(include_str!("../../../../../../../robots/s50/robot.sdf")).unwrap()
}

#[test]
fn light_cap_press_hold_and_release_dissipates_without_chatter() {
    // A guided, freely accelerating cap at the SDF mass. No chassis or
    // joint solver to mask the sign of a one-step damping impulse.
    let model = model();
    let cap = model.links.iter().position(|l| l.name == "lds_cap").unwrap();
    let mut d = Dynamics::new(&model, model.floor_friction[0].1[0]);
    d.step([0.; 2]);
    for (i, parts) in d.parts.iter_mut().enumerate() {
        if i != cap {
            parts.clear();
        }
    }
    let link = d.links[cap];
    let mass = d.bodies[link].mass();
    assert_eq!(mass, model.links[cap].mass);
    let handle = d.parts[cap][0];
    let local = *d.colliders[handle].position_wrt_parent().unwrap();
    let top = d.colliders[handle].shape().compute_aabb(&local).maxs.z;
    for xml in [BAG, SOFA] {
        let spec = soft::parse(xml).unwrap().remove(0);
        for preload in [2.3, 3.2, 6.2] {
            d.set_soft(std::slice::from_ref(&spec), Pose::IDENTITY);
            // Put the actual cap collider against the flat underside of
            // a sample. Only the vertical guide is integrated here.
            let mut measure = |depth: f64, v: f64| {
                let pose = Pose::from_translation(Vector::Z * (depth - top));
                d.bodies[link].set_position(pose, false);
                d.colliders[handle].set_position(pose * local);
                d.velocities[cap] = (Vector::Z * v, Vector::ZERO);
                d.press_soft();
                let load = -d.bodies[link].user_force().z;
                d.finish_soft();
                load
            };
            let spring = |depth: f64| spec.elastic(depth, depth * spec.retained(), -1.).0;
            let (mut low, mut high) = (0., spec.limit());
            for _ in 0..55 {
                let d = 0.5 * (low + high);
                if spring(d) < preload {
                    low = d
                } else {
                    high = d
                }
            }
            // Press up to the preload at 0.30 m/s, then let the mass
            // settle against that constant force and release it freely.
            let mut depth = 0.;
            let mut work = 0.;
            while depth < high {
                let next = (depth + 0.30 * DT).min(high);
                let mid = 0.5 * (depth + next);
                work += measure(mid, 0.30) * (next - depth);
                depth = next;
            }
            let mut v = 0.30;
            let incoming = 0.5 * mass * v * v;
            let mut previous = 0.;
            let mut crossed = false;
            for step in 0..160 {
                let f = measure(depth, v);
                if step == 0 {
                    assert!(
                        f >= preload && (f - preload) * DT <= mass * v + 1e-10,
                        "{xml} {preload} N: f={f}"
                    );
                }
                // A decaying spring can cross the preload. Numerical
                // chatter alternates sides on successive 400 Hz samples.
                let error = f - preload;
                let crossing = error * previous < -1e-12;
                assert!(!(crossed && crossing), "{xml} {preload} N chatter at step {step}");
                crossed = crossing;
                previous = error;
                v += (preload - f) * DT / mass;
                depth += v * DT;
                work += preload * v * DT;
            }
            assert!(v.abs() < 1e-6 && previous.abs() < 1e-5);
            while depth > 0. {
                let f = measure(depth, v);
                assert!(f.is_finite() && f >= 0.);
                v -= f * DT / mass;
                assert!(v < 0.);
                depth += v * DT;
            }
            let returned = 0.5 * mass * v * v;
            println!(
                "{} {preload} N: {:.6} J in, {returned:.6} J out",
                spec.element(),
                work + incoming
            );
            assert!(returned <= work + incoming);
        }
    }
}

// Hold the real collider 2 mm into one vertical foam face or between
// two opposed faces. Only the vertical guide is free, so the preload
// does no work. Return the total small-slip gain on this link.
fn vertical_drag(name: &str, faces: usize) -> f64 {
    let m = model();
    let i = m.links.iter().position(|l| l.name == name).unwrap();
    let mut d = Dynamics::new(&m, m.floor_friction[0].1[0]);
    d.step([0.; 2]);
    let link = d.links[i];
    let mass = d.bodies[link].mass();
    assert_eq!(mass, m.links[i].mass);
    // Isolate the cap or the caster tread (without the inset shoulder).
    let handle = d.parts[i][0];
    for parts in &mut d.parts {
        parts.clear();
    }
    d.parts[i].push(handle);
    let local = *d.colliders[handle].position_wrt_parent().unwrap();
    let radius = d.colliders[handle].shape().compute_aabb(&local).maxs.x;
    let mut foam = soft::parse(SOFA).unwrap().remove(0);
    foam.friction = 0.30;
    foam.pose.translation.x = foam.half.x + radius - 0.002;
    let mut samples = vec![foam.clone()];
    if faces == 2 {
        foam.pose.translation.x *= -1.;
        samples.push(foam);
    }
    d.set_soft(&samples, Pose::IDENTITY);
    let mut measure = |z, velocity| {
        let pose = Pose::from_translation(Vector::Z * z);
        d.bodies[link].set_position(pose, false);
        d.colliders[handle].set_position(pose * local);
        d.velocities[i] = (velocity, Vector::ZERO);
        d.press_soft();
        assert_eq!(d.soft_contacts.len(), faces);
        for body in &d.furnishings {
            assert!((2.8..3.3).contains(&body.stats.load));
        }
        let force = d.bodies[link].user_force();
        d.finish_soft();
        force
    };

    // Probe the normal dashpots independently of the preloads.
    let zero = measure(0.2, Vector::ZERO);
    let normal = (zero.x - measure(0.2, Vector::X * 0.01).x) / 0.01;
    assert!(
        normal > 0. && normal * DT <= mass + 1e-9,
        "{name}: normal gain {normal}"
    );
    let gain = (zero.z - measure(0.2, Vector::Z * 0.01).z) / 0.01;

    // Pull up, coast, pull down and coast. Integrate the measured force
    // at 400 Hz. Midpoint displacement gives the exact work of each
    // constant pull over its step, including the first step from rest.
    let (mut z, mut v, mut work) = (0.2, 0., 0.);
    let mut flips = 0;
    let mut excess = 0.0_f64;
    for direction in [1., -1.] {
        let start = z;
        let mut previous = 0.;
        for step in 0..200 {
            let pull = if step < 40 { 0.01 * direction } else { 0. };
            let f = measure(z, Vector::Z * v).z;
            if previous * f < -1e-14 {
                flips += 1;
            }
            previous = f;
            let next = v + (pull + f) * DT / mass;
            let dz = 0.5 * (v + next) * DT;
            work += pull * dz;
            z += dz;
            v = next;
            excess = excess.max(0.5 * mass * v * v - work);
        }
        assert!((z - start) * direction > 0.);
    }
    println!(
        "{name}, {faces} face(s): normal {normal:.6}, tangent {gain:.6} N s/m, \
         {flips} flips, work {work:.6e} J, peak excess {excess:.6e} J, final v {v:.6e} m/s"
    );
    assert_eq!(flips, 0, "{name}: alternating tangential force");
    // At either rim a vertical impulse has the full radius as its
    // moment arm about Y. Using the normal's mass would miss that term.
    let effective = (mass.recip() + radius.powi(2) / m.links[i].inertia[1]).recip();
    assert!(gain > 0. && gain * DT <= effective + 1e-8, "{name}: slip gain {gain}");
    assert!(work > 0. && excess < 1e-12 && v.abs() < 1e-7 && (z - 0.2).abs() < 1e-7);
    gain
}

#[test]
fn cap_vertical_drag_dissipates_without_chatter() {
    vertical_drag("lds_cap", 1);
}

#[test]
fn caster_vertical_drag_dissipates_without_chatter() {
    vertical_drag("caster_wheel", 1);
}

#[test]
fn two_faces_share_the_caps_vertical_drag_budget() {
    let pair = vertical_drag("lds_cap", 2);
    let single = vertical_drag("lds_cap", 1);
    // Both cases saturate. A separate budget per furnishing doubles the gain.
    assert!((pair - single).abs() < 1e-5, "pair {pair}, single {single}");
}

#[test]
fn the_shell_trips_and_motion_repeats_bit_for_bit() {
    let model = model();
    for kind in ["square", "sofa-side"] {
        let trial = synthetic(kind, 0.30);
        let sample = || {
            let (mut d, _) = prepare(&trial, &model);
            let mut integral = [0.; 2];
            let mut tripped = false;
            let mut trace = Vec::new();
            for _ in 0..760 {
                d.step(drive(d.state(), (trial.speed, 0.), &mut integral));
                let s = d.state();
                tripped |= -s.bumper >= model.bumper_trigger && s.bumper_contact.is_some();
                let a = d.soft_stats(0);
                trace.push(
                    [
                        s.origin[0],
                        s.origin[1],
                        s.origin[2],
                        s.attitude[1],
                        s.attitude[2],
                        s.bumper,
                        s.wheels[0].angle,
                        s.wheels[1].angle,
                        a.bumper,
                        a.dent,
                        a.shift[0],
                        a.shift[1],
                        a.energy,
                        a.work,
                    ]
                    .map(f64::to_bits),
                );
            }
            assert!(tripped, "{kind}: did not close a switch");
            assert!(d.soft_stats(0).dent > 0.);
            trace
        };
        let a = sample();
        let b = sample();
        for (i, (x, y)) in a.iter().zip(b).enumerate() {
            assert_eq!(x, &y, "{kind}, step {i}");
        }
    }
}

// Robot energy including gravity, gear-reflected rotor inertia and spring
// preload. The shell's force ramps over the first PRELOAD_RAMP of travel.
fn robot_energy(d: &Dynamics, m: &Model) -> f64 {
    let s = d.state();
    let links: f64 = m
        .links
        .iter()
        .enumerate()
        .map(|(i, link)| {
            let (v, omega) = d.velocities[i];
            let b = &d.bodies[d.links[i]];
            let w = b.rotation().inverse() * omega;
            let [a, b1, c] = link.inertia;
            link.mass * (GRAVITY * b.translation().z + 0.5 * v.length_squared())
                + 0.5 * (a * w.x.powi(2) + b1 * w.y.powi(2) + c * w.z.powi(2))
        })
        .sum();
    links
        + m.joints
            .iter()
            .map(|j| {
                let q = match j.name.as_str() {
                    "suspension_left" => s.suspension[0],
                    "suspension_right" => s.suspension[1],
                    "lds_cap_press" => s.lds_cap.unwrap_or(0.),
                    "front_bumper_slide" => {
                        let x = -s.bumper;
                        let ramp = if x <= PRELOAD_RAMP {
                            0.5 * x.powi(2) / PRELOAD_RAMP
                        } else {
                            x - 0.5 * PRELOAD_RAMP
                        };
                        return j.spring_stiffness * (0.5 * x.powi(2) + j.spring_reference * ramp);
                    }
                    "drive_left" | "drive_right" => {
                        let i = usize::from(j.name == "drive_right");
                        return 0.5 * j.rotor_inertia * s.wheels[i].speed.powi(2);
                    }
                    _ => return 0.,
                };
                0.5 * j.spring_stiffness * (q - j.spring_reference).powi(2)
            })
            .sum::<f64>()
}

// Normal impulse force on the shell from rigid objects, and largest
// negative signed distance of a retained robot/obstacle contact. Excludes
// floor supports and intended compression of the compliant skin.
fn hard_contacts(d: &Dynamics) -> (f64, f64) {
    let mut force = 0.;
    let mut depth = 0.0_f64;
    for (i, parts) in d.parts.iter().enumerate() {
        for p in 0..parts.len() {
            for m in d.manifolds(i, p) {
                if d.floor.contains(&m.other) {
                    continue;
                }
                for (_, dist, impulse) in m.points {
                    depth = depth.max(-dist);
                    if i == d.bumper_link {
                        force += impulse / DT;
                    }
                }
            }
        }
    }
    (force, depth)
}

// A separate display-surface check. At 40 Hz, project every skin
// vertex inside a robot part back onto that part. This can reveal cloth
// clipping between pressure samples even when the hard stops hold.
fn skin_overlap(d: &Dynamics) -> f64 {
    let mut depth = 0.0_f64;
    let parts: Vec<_> = d
        .parts
        .iter()
        .flatten()
        .map(|&h| {
            let c = &d.colliders[h];
            (h, c, c.shape().compute_aabb(c.position()))
        })
        .collect();
    for b in &d.furnishings {
        for &v in b.skin.vertices.iter() {
            let at = b.skin.pose * v;
            for &(h, c, ref aabb) in &parts {
                if at.cmplt(aabb.mins).any() || at.cmpgt(aabb.maxs).any() {
                    continue;
                }
                let local = c.position().inverse_transform_point(at);
                let projection = c.shape().project_local_point(local, false);
                if projection.is_inside && d.hooks.coverage.keeps(h, local) {
                    depth = depth.max(local.distance(projection.point));
                }
            }
        }
    }
    depth
}

fn run(t: &Trial, out: &Path) {
    let model = model();
    let (mut d, count) = prepare(t, &model);
    let initial = robot_energy(&d, &model);
    let mut integral = [0.1 / 0.65 + 2. * t.speed; 2];
    let mut series = BufWriter::new(std::fs::File::create(out.join(format!("{}.csv", t.name))).unwrap());
    writeln!(series, "step,phase,x,y,z,yaw,pitch,v,bumper,switch,force,cap_force,hard_overlap,compression,dent,lift,dx,dy,load,bridge,robot_delta,soft_energy,soft_work,cap,skin_overlap").unwrap();
    let side_view = t.name == "square-30";
    let mut slices = (side_view || t.name == "corner-30").then(|| {
        let file = if side_view { "section.csv" } else { "plan-section.csv" };
        BufWriter::new(std::fs::File::create(out.join(file)).unwrap())
    });
    let retreat = (t.retreat * RATE).round() as usize;
    let mut step = 0usize;
    let mut elapsed = Duration::ZERO;
    let mut side = None;
    let mut bridge = 0.;
    let mut forward = 0;
    let mut peak_load = 0.0_f64;
    let mut peak_bump = 0.0_f64;
    let mut peak_dent = 0.0_f64;
    let mut trip = false;
    let mut last_load = 0.;
    let mut released = 0;
    loop {
        if let Some(f) = &mut slices {
            if step % 20 == 0 {
                for tri in d.soft_triangles(0) {
                    let mut cross = Vec::new();
                    for i in 0..3 {
                        let (a, b) = (tri[i], tri[(i + 1) % 3]);
                        let (axis, height) = if side_view { (1, 0.) } else { (2, 0.075) };
                        let v = 3 - axis;
                        if (a[axis] > height) != (b[axis] > height) {
                            let u = (a[axis] - height) / (a[axis] - b[axis]);
                            cross.push([a[0] + u * (b[0] - a[0]), a[v] + u * (b[v] - a[v])]);
                        }
                    }
                    if let [a, b] = cross[..] {
                        if a == b {
                            continue;
                        }
                        writeln!(f, "{step},{},{},{},{}", a[0], a[1], b[0], b[1]).unwrap();
                    }
                }
            }
        }
        let s = *d.state();
        let (phase, target) = if step < (t.seconds * RATE).round() as usize {
            (0, (t.speed, 0.))
        } else if step - forward < retreat {
            if step == forward {
                integral = [-0.46; 2];
            }
            (1, (-0.18, 0.))
        } else if step - forward < retreat + 400 {
            (2, (0., 0.))
        } else {
            break;
        };
        if phase == 0 {
            forward += 1;
        }
        let duty = if phase == 2 {
            [0.; 2]
        } else {
            drive(&s, target, &mut integral)
        };
        let start = Instant::now();
        d.step(duty);
        elapsed += start.elapsed();
        step += 1;
        let next = *d.state();
        for i in 0..2 {
            bridge += duty[i] * d.wheels[i].stall * (next.wheels[i].angle - s.wheels[i].angle);
        }
        let (mut force, overlap) = hard_contacts(&d);
        let (mut cap, mut compression, mut dent, mut lift, mut dx, mut dy, mut load, mut energy, mut work) =
            (0., 0.0_f64, 0.0_f64, 0.0_f64, 0., 0., 0., 0., 0.);
        for i in 0..count {
            let a = d.soft_stats(i);
            force += a.bumper;
            cap += a.cap;
            compression = compression.max(a.compression);
            dent = dent.max(a.dent);
            lift = lift.max(a.lift);
            dx += a.shift[0];
            dy += a.shift[1];
            load += a.load;
            energy += a.energy;
            work += a.work;
        }
        last_load = load;
        if load > 0. {
            released = step;
        }
        peak_bump = peak_bump.max(force);
        peak_load = peak_load.max(load);
        peak_dent = peak_dent.max(dent);
        // Same centre band and last-contact retention as physics::levels.
        side = next.bumper_contact.or(if next.bumper < 0. { side } else { None });
        let mask = side
            .filter(|_| -next.bumper >= model.bumper_trigger)
            .map_or(0, |y| u8::from(y >= -0.010) | u8::from(y <= 0.010) << 1);
        trip |= mask > 0;
        let [x, y, z] = next.origin;
        let [_, pitch, yaw] = next.attitude;
        let v = s.velocity[0] * s.attitude[2].cos() + s.velocity[1] * s.attitude[2].sin();
        let clip = if step % 10 == 0 {
            skin_overlap(&d).to_string()
        } else {
            String::new()
        };
        writeln!(series, "{step},{phase},{x},{y},{z},{yaw},{pitch},{v},{},{mask},{force},{cap},{overlap},{compression},{dent},{lift},{dx},{dy},{load},{bridge},{},{energy},{work},{},{clip}",
            -next.bumper, robot_energy(&d, &model) - initial, -next.lds_cap.unwrap_or_default()).unwrap();
    }
    let mean = elapsed.as_secs_f64() * 1e6 / step as f64;
    std::fs::write(out.join(format!("{}.us", t.name)), format!("{mean}\n")).unwrap();
    println!("{}: {step} steps {mean:.2} us/step, peak load {peak_load:.2} N, shell {peak_bump:.2} N, dent {:.2} mm, switch {trip}, final {:.3?}, remaining load {last_load:.3} N", t.name, peak_dent*1000., d.state().origin);
    // Detached material coupon. After the retreat and coast the rig removes
    // the robot, so even a wedged robot cannot keep loading the sample.
    for k in 1..=24000 {
        if count > 0 {
            d.relax_soft();
        }
        if (step + k - released) % 40 != 0 {
            continue;
        }
        let (mut dent, mut dx, mut dy, mut energy, mut work) = (0.0_f64, 0., 0., 0., 0.);
        for i in 0..count {
            let a = d.soft_stats(i);
            dent = dent.max(a.dent);
            dx += a.shift[0];
            dy += a.shift[1];
            energy += a.energy;
            work += a.work;
        }
        writeln!(
            series,
            "{},3,,,,,,,,,,,,,{dent},,{dx},{dy},,,,{energy},{work},,",
            step + k
        )
        .unwrap();
    }
}

#[test]
#[ignore = "writes 400 Hz force, motion, energy and section measurements"]
fn soft_mechanical_survey() {
    let out = std::path::PathBuf::from(std::env::var_os("SWEEPERSIM_SOFT_RIG").unwrap());
    std::fs::create_dir_all(&out).unwrap();
    let mut trials = Vec::new();
    for name in [
        "square",
        "oblique",
        "rim",
        "rim-low",
        "wall",
        "corner",
        "sofa-side",
        "wood-side",
        "sofa-end",
        "wood-end",
    ] {
        for speed in [0.30, 0.06] {
            trials.push(synthetic(name, speed));
        }
    }
    if let Ok(only) = std::env::var("SWEEPERSIM_SOFT_ONLY") {
        trials.retain(|t| only.split(',').any(|name| t.name == name));
    }
    let threads = std::env::var("SWEEPERSIM_SOFT_THREADS").ok().map_or(1, |s| s.parse().unwrap());
    std::thread::scope(|scope| {
        for i in 0..threads {
            let (trials, out) = (&trials, &out);
            scope.spawn(move || {
                for t in trials.iter().skip(i).step_by(threads) {
                    run(t, out);
                }
            });
        }
    });
}
