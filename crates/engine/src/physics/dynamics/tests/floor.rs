// SPDX-License-Identifier: Apache-2.0
//! What the floor is made of: slots, steps, ledges, seams, grooves and meshes.

use super::*;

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
fn joints_run_past_their_stops_by_under_a_quarter_millimetre() {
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
            println!(
                "post at y = {y}, {fastest:.3} m/s: shell {:.4} mm past its stop",
                (-0.009 - low) * 1e3
            );
            assert!(-low > 0.0089, "{low}");
            worst = worst.max(-0.009 - low);
        }
    }
    assert!(worst < 1e-4, "{worst}");

    // The left wheel dropping into a pit at 0.42 m/s: 0.055 mm past its
    // stop with the model's limits; with the moving stops the wheel
    // stops early and falls the rest of the way onto the model's limit,
    // running from 0.01 to 0.22 mm past by where the pit's edge falls
    // between two steps.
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
    println!(
        "pit at full duty: suspension {:.4} mm past its stop",
        (-0.014 - low) * 1e3
    );
    assert!(-low > 0.0139 && -0.014 - low < 2.5e-4, "{low}");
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
    assert!(
        upper
            .iter()
            .all(|r| r.is_some_and(|r| (r - 0.015).abs() < 0.002)),
        "{upper:?}"
    );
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
    assert!(
        now.iter()
            .any(|r| r.is_some_and(|r| (r - 0.045).abs() < 0.003)),
        "{now:?}"
    );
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
    assert!(
        s.axle[0] - rest.axle[0] > 0.0095 && speed(&s) < 1e-3,
        "{:?}",
        s.axle
    );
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
        (
            "outside",
            [
                block([0.0, -2.465, -0.5], [5.0, 2.535, 0.5], 0.70),
                block([0.0, 2.6245, -0.5], [5.0, 2.5, 0.5], 0.70),
            ],
        ),
        (
            "inside",
            [
                block([0.0, -2.5, -0.5], [5.0, 2.6145, 0.5], 0.70),
                block([0.0, 2.68, -0.5], [5.0, 2.5, 0.5], 0.70),
            ],
        ),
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
        assert!(
            (s.suspension[0] - rest.suspension[0]).abs() < 0.001,
            "{:?}",
            s.suspension
        );
        assert!(s.attitude[0].abs() < 0.6 * DEG, "{:?}", s.attitude);
        assert!(
            (s.wheels[0].load - rest.wheels[0].load).abs() < 1.5,
            "{:?}",
            s.wheels
        );
        assert!(speed(&s) < 1e-4, "{:?}", s.velocity);
    }
}

#[test]
fn a_floor_ray_without_a_direction_sees_nothing() {
    let d = settled(0.70);
    assert_eq!(d.floor_ray([0.0, 0.0, 0.05], [0.0; 3], 0.1), None);
    assert_eq!(
        d.floor_ray([0.0, 0.0, 0.05], [f64::NAN, 0.0, -1.0], 0.1),
        None
    );
    let down = d
        .floor_ray([0.0, 0.0, 0.05], [0.0, 0.0, -2.0], 0.1)
        .unwrap();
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
        block(
            [(x0 + x1) / 2.0, 0.0, -0.05],
            [(x1 - x0) / 2.0, 5.0, 0.05],
            0.70,
        )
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

const MODELS: [&str; sweepersim_robot_catalog::ROBOTS.len()] = {
    let mut all = [""; sweepersim_robot_catalog::ROBOTS.len()];
    let mut i = 0;
    while i < all.len() {
        all[i] = sweepersim_robot_catalog::ROBOTS[i].sdf;
        i += 1;
    }
    all
};

/// A closed box of a mesh layer, twelve triangles wound outwards, in a
/// frame turned by `yaw` about +Z through `c`: `u` along the turned X
/// axis, `v` along the turned Y axis.
fn mesh_box(
    rows: &mut Vec<[f64; 9]>,
    c: [f64; 2],
    yaw: f64,
    [u0, u1]: [f64; 2],
    [v0, v1]: [f64; 2],
    [z0, z1]: [f64; 2],
) {
    let (s, k) = yaw.sin_cos();
    let at = |u: f64, v: f64, z: f64| [c[0] + u * k - v * s, c[1] + u * s + v * k, z];
    let mut quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| {
        for t in [[a, b, c], [a, c, d]] {
            rows.push([
                t[0][0], t[0][1], t[0][2], t[1][0], t[1][1], t[1][2], t[2][0], t[2][1], t[2][2],
            ]);
        }
    };
    quad(
        at(u1, v0, z0),
        at(u1, v1, z0),
        at(u1, v1, z1),
        at(u1, v0, z1),
    );
    quad(
        at(u0, v0, z0),
        at(u0, v0, z1),
        at(u0, v1, z1),
        at(u0, v1, z0),
    );
    quad(
        at(u0, v1, z0),
        at(u1, v1, z0),
        at(u1, v1, z1),
        at(u0, v1, z1),
    );
    quad(
        at(u0, v0, z0),
        at(u0, v0, z1),
        at(u1, v0, z1),
        at(u1, v0, z0),
    );
    quad(
        at(u0, v0, z1),
        at(u1, v0, z1),
        at(u1, v1, z1),
        at(u0, v1, z1),
    );
    quad(
        at(u0, v0, z0),
        at(u0, v1, z0),
        at(u1, v1, z0),
        at(u1, v0, z0),
    );
}

/// A mesh floor of boards 10 mm thick on a sub-floor, the top at z = 0:
/// one board, or two with a groove `gap` wide and 10 mm deep between
/// them, its near edge through `c` and its normal at `yaw`.
fn boards(c: [f64; 2], yaw: f64, gap: Option<f64>) -> crate::scene::mesh::MeshScene {
    let mut rows = Vec::new();
    mesh_box(&mut rows, c, yaw, [-5.0, 5.0], [-5.0, 5.0], [-0.3, -0.01]);
    match gap {
        Some(gap) => {
            mesh_box(&mut rows, c, yaw, [-5.0, 0.0], [-5.0, 5.0], [-0.01, 0.0]);
            mesh_box(&mut rows, c, yaw, [gap, 5.0], [-5.0, 5.0], [-0.01, 0.0]);
        }
        None => mesh_box(&mut rows, c, yaw, [-5.0, 5.0], [-5.0, 5.0], [-0.01, 0.0]),
    }
    crate::scene::mesh::MeshScene::new(crate::scene::mesh::tests::patch(&rows), None, None)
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
        let axle = model
            .joints
            .iter()
            .find(|j| j.name == "caster_axle")
            .unwrap();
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
                let (mut drop, mut side, mut turned, mut across) =
                    (0.0_f64, 0.0_f64, 0.0_f64, f64::MIN);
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
                assert!(
                    across > gap + 0.02,
                    "{} {gap} {angle}: {across}",
                    model.name
                );
                assert!(drop < 0.001, "{} {gap} {angle}: {drop}", model.name);
                // Nor do the groove's edges hold the roller sideways.
                assert!(side < 2.0, "{} {gap} {angle}: {side}", model.name);
            }
        }
    }
}

/// The IMU's gyroscope count, rad/s (`imu::bosch_raw`).
const GYRO_COUNT: f64 = 0.001_065_910_91;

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
        assert!(
            (f.pivot[0] - expected).abs() < 0.07 * expected,
            "{name}: {}",
            f.pivot[0]
        );
        assert!(
            f.pivot[1] < 0.005 && f.pivot[3].abs() < 0.01,
            "{name}: {:?}",
            f.pivot
        );
        assert!(
            f.straight[1].abs() < 0.002 && f.straight[2].abs() < 0.2 * DEG,
            "{name}: {:?}",
            f.straight
        );
        assert!(f.rest.iter().all(|w| *w < 1e-4), "{name}: {:?}", f.rest);
        rows.push(f);
    }
    // Within a few per cent of each other.
    let (a, b) = (&rows[0], &rows[1]);
    assert!(
        (a.pivot[0] - b.pivot[0]).abs() < 0.02 * a.pivot[0],
        "{} {}",
        a.pivot[0],
        b.pivot[0]
    );
    assert!(
        (a.straight[0] - b.straight[0]).abs() < 0.02 * a.straight[0],
        "{} {}",
        a.straight[0],
        b.straight[0]
    );
}

#[test]
fn a_finely_cut_floor_gives_the_solver_nothing_from_under_the_body() {
    // 2 cm cells under the whole robot, as a modelled rug has.
    let mut rows = Vec::new();
    for i in -15..15 {
        for j in -15..15 {
            let [x, y, x1, y1] = [i, j, i + 1, j + 1].map(|n| f64::from(n) * 0.02);
            rows.push([x, y, 0.0, x1, y, 0.0, x1, y1, 0.0]);
            rows.push([x, y, 0.0, x1, y1, 0.0, x, y1, 0.0]);
        }
    }
    let floor = crate::scene::mesh::tests::patch(&rows);
    let mut d = Dynamics::new(&s50(), 0.70);
    d.install_mesh(
        &crate::scene::mesh::MeshScene::new(floor, None, None),
        Pose::IDENTITY,
        0.5,
    );
    run(&mut d, 0.2, [0.3; 2]);
    let rolling = |c| d.hooks.treads.contains(&c) || d.hooks.shoulders.contains(&c);
    let (mut body, mut wheels) = (0, 0);
    for pair in d.narrow_phase.contact_pairs() {
        let count: usize = pair
            .manifolds()
            .iter()
            .map(|m| m.data.solver_contacts.len())
            .sum();
        if rolling(pair.collider1) || rolling(pair.collider2) {
            wheels += count;
        } else {
            body += count;
        }
    }
    assert!(
        body == 0 && wheels > 0,
        "{body} contacts under the body, {wheels} at the wheels"
    );
}
