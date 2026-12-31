// SPDX-License-Identifier: Apache-2.0
//! A physical S50, no firmware, against soft bodies: the forces stay passive
//! and the motion repeats.
use super::*;
use crate::physics::soft;

// Synthetic unmeasured shapes, padding and wall friction.
const BAG: &str = r#"<soft><sack center="0 0 0.25" size="1 1 0.64" floor="0" yaw="0"/></soft>"#;
const SOFA: &str =
    r#"<soft><upholstery center="0 0 0.2" size="2 1 0.4" yaw="0" thickness="0.022"/></soft>"#;

struct Trial {
    material: Vec<soft::Spec>,
    pose: [f64; 3],
    speed: f64,
}

/// `square`: head on into the sack; `sofa-side`: its flank on the sofa.
fn synthetic(name: &str, speed: f64) -> Trial {
    let (material, pose) = match name {
        "square" => (BAG, [-0.80, 0., 0.]),
        "sofa-side" => (SOFA, [0., -0.86, FRAC_PI_2]),
        _ => unreachable!("{name}"),
    };
    Trial {
        material: soft::parse(material).unwrap(),
        pose,
        speed,
    }
}

fn prepare(trial: &Trial, model: &Model) -> Dynamics {
    let mut d = Dynamics::new(model, model.floor_friction[0].1[0]);
    let [x, y, yaw] = trial.pose;
    d.set_soft(&trial.material, Pose::IDENTITY);
    d.place(x, y, yaw);
    for _ in 0..400 {
        d.step([0.; 2]);
    }
    d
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
    Model::parse(include_str!("../../../../../../robots/s50/robot.sdf")).unwrap()
}

#[test]
fn light_cap_press_hold_and_release_dissipates_without_chatter() {
    // A guided, freely accelerating cap at the SDF mass. No chassis or
    // joint solver to mask the sign of a one-step damping impulse.
    let model = model();
    let cap = model
        .links
        .iter()
        .position(|l| l.name == "lds_cap")
        .unwrap();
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
                assert!(
                    !(crossed && crossing),
                    "{xml} {preload} N chatter at step {step}"
                );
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
    assert!(
        gain > 0. && gain * DT <= effective + 1e-8,
        "{name}: slip gain {gain}"
    );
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
            let mut d = prepare(&trial, &model);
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
