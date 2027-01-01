// SPDX-License-Identifier: Apache-2.0
//! The robot standing: level, still, and its state as read.

use super::*;

#[test]
fn soft_step_restores_every_links_external_force_and_torque() {
    let furniture = crate::physics::soft::parse(
        r#"<soft><upholstery center="0.31 0 0.1" size="0.2 0.9 0.2"/></soft>"#,
    )
    .unwrap();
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
        assert!(
            loaded > 1,
            "expected sustained bumper loading, preload {preload}"
        );
    }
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
    assert_eq!(
        order[order.len() - 2..],
        ["caster_axle", "caster_arm_mount"]
    );
    let mut d = Dynamics::new(&model, 0.70);
    run(&mut d, 1.0, [0.0; 2]);
    let s = *d.state();
    let weight = model.links.iter().map(|l| l.mass).sum::<f64>() * GRAVITY;
    let loads = s.wheels[0].load + s.wheels[1].load + s.caster_load;
    println!(
        "castor {:.3} N, loads {loads:.3} N of {weight:.3} N",
        s.caster_load
    );
    assert_eq!(d.caster_links.len(), 3);
    assert!(
        (loads - weight).abs() < 0.01 * weight && s.caster_load > 4.0,
        "{loads}"
    );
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
        include_str!("../../../../../../robots/s6-pure/robot.sdf"),
        include_str!("../../../../../../robots/mjstg1/robot.sdf"),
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
        assert!(
            still.moved < 1e-6 && still.turned < 5e-6 && still.spin < 2e-4,
            "{}",
            model.name
        );
        assert!(
            still.wheels.iter().all(|a| *a < 1e-5),
            "{} {:?}",
            model.name,
            still.wheels
        );
    }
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
    assert!(
        s.attitude[2] > TAU && rolled > 2.0 * DEG,
        "{:?}",
        s.attitude
    );
    assert!(worst < 1e-12, "{worst}");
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
        assert!(
            s.moved < creep && s.turned < 10.0 * creep && s.spin < 1e-4,
            "{name}"
        );
        assert!(
            s.energy[1] <= s.energy[0] * 1.01 + 1e-12,
            "{name} {:?}",
            s.energy
        );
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
    // at 6 mrad/s, and rises and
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
        Block {
            center: [upper.x, upper.y, -0.5],
            half: [5.0, 5.0, 0.5],
            yaw: 30.0 * DEG,
            friction: 0.70,
        },
        Block {
            center: [lower.x, lower.y, -0.51],
            half: [5.0, 5.0, 0.5],
            yaw: 30.0 * DEG,
            friction: 0.70,
        },
    ]));
    run(&mut d, 1.0, [0.0; 2]);
    let s = *d.state();
    println!(
        "across the step: roll {:.2}°, pitch {:.2}°, loads {:.2} {:.2} castor {:.2} N",
        s.attitude[0] / DEG,
        s.attitude[1] / DEG,
        s.wheels[0].load,
        s.wheels[1].load,
        s.caster_load
    );
    assert!(s.attitude[0] > 1.0 * DEG, "{:?}", s.attitude);
    check("across a tilted step edge", &mut d, 1e-8);
}

/// The chassis and wheel velocities come from the solver sample that
/// the joint speeds come from, the last one of the step.
#[test]
fn body_velocities_belong_to_the_end_of_the_step() {
    let model = s50();
    let drive = ["drive_left", "drive_right"].map(|name| {
        model
            .joints
            .iter()
            .find(|j| j.name == name)
            .unwrap()
            .clone()
    });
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
    // 4 % in an optimised build and 8 % in a debug build, whose rounding takes
    // the hit another way; a velocity a substep old would be at 100 %.
    assert!(worst < 0.15 * jump, "{worst}");
}
