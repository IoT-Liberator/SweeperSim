// SPDX-License-Identifier: Apache-2.0
//! The K10+ standing as it was weighed and measured (see its README.md).
use super::*;

fn k10_plus() -> Model {
    Model::parse(include_str!("../../../../../../robots/k10-plus/robot.sdf")).unwrap()
}

/// A scale's reading in grams, as newtons.
fn grams(g: f64) -> f64 {
    g * 1e-3 * GRAVITY
}

#[test]
fn it_weighs_on_its_wheels_and_castor_what_the_scales_read() {
    let model = k10_plus();
    let mass: f64 = model.links.iter().map(|l| l.mass).sum();
    assert!((mass - 2.466).abs() < 1e-4, "{mass} kg");
    let mut d = Dynamics::new(&model, 0.68);
    run(&mut d, 2.0, [0.0; 2]);
    let s = *d.state();
    let read = [s.wheels[0].load, s.wheels[1].load, s.caster_load];
    for (load, scale) in read.into_iter().zip([890.0, 926.0, 650.0]) {
        assert!((load - grams(scale)).abs() < grams(15.0), "{read:?} N");
    }
    // Both wheels are fully in, and the robot lies still on them.
    assert!(
        s.suspension.iter().all(|q| q.abs() < 1e-4),
        "{:?} m",
        s.suspension
    );
    let still = held_still(&mut d, &model, 0.0, 2.0);
    let creep = still.moved / 2.0;
    println!("loads {read:.3?} N; jitter {:.1e} m/s, spin {:.1e} rad/s, turned {:.1e} rad, creep {creep:.1e} m/s", still.jitter, still.spin, still.turned);
    assert!(
        creep < 5e-6 && still.jitter < 1e-4 && still.spin < 1e-4,
        "{creep} m/s, {} m/s, {} rad/s",
        still.jitter,
        still.spin
    );
}

#[test]
fn a_wheel_is_fully_in_from_610_g_on_it() {
    // The chassis' mass is set, centred between the wheels' sides, so that
    // each wheel carries a little more and a little less than 610 g.
    for (chassis, newtons) in [(1.39, grams(610.0) + 0.3), (1.22, grams(610.0) - 0.3)] {
        let mut model = k10_plus();
        model.links[0].mass = chassis;
        model.links[0].inertial[1] = 0.0;
        let mut d = Dynamics::new(&model, 0.68);
        run(&mut d, 2.0, [0.0; 2]);
        let s = *d.state();
        for side in 0..2 {
            let (load, travel) = (s.wheels[side].load, s.suspension[side]);
            println!("chassis {chassis} kg: {load:.2} N, {:.3} mm", travel * 1e3);
            assert!((load - newtons).abs() < 0.15, "{load} N");
            if newtons > grams(610.0) {
                assert!(travel.abs() < 1e-4, "not fully in: {travel} m");
            } else {
                assert!(travel < -1e-3, "fully in: {travel} m");
            }
        }
    }
}

/// Each wheel is on an arm that swings about a pivot ahead of it, so the
/// floor's push on a tyre turns the arm: forwards it takes the wheel down off
/// its stop, backwards it presses it on. Each wheel here carries 0.3 N more
/// than pushes it in, and pushes a low block that lifts the nose little.
#[test]
fn a_lightly_loaded_wheel_leaves_its_stop_pushing_forwards_and_not_backwards() {
    let mut model = k10_plus();
    model.links[0].mass = 1.39;
    model.links[0].inertial[1] = 0.0;
    for way in [1.0, -1.0] {
        let mut d = Dynamics::new(&model, 0.68);
        run(&mut d, 1.0, [0.0; 2]);
        d.add_box(block([0.2 * way, 0.0, 0.0115], [0.05, 0.5, 0.0115], 0.5));
        run(&mut d, 3.0, [way; 2]);
        let s = *d.state();
        assert!(s.touching);
        for travel in s.suspension {
            if way > 0.0 {
                assert!(travel < -5e-3, "still in: {travel} m");
            } else {
                assert!(travel.abs() < 5e-4, "off its stop: {travel} m");
            }
        }
    }
}

#[test]
fn the_bumper_switch_clicks_at_3_mm_under_its_measured_force() {
    let model = k10_plus();
    let slide = model
        .joints
        .iter()
        .find(|j| j.name == "front_bumper_slide")
        .unwrap();
    assert_eq!(
        (model.bumper_trigger, slide.limits),
        (0.003, Some([-0.004, 0.0]))
    );
    // Nose down on a kitchen scale the robot reads 420 g at the click: the
    // spring and the bumper's own 120 g, so the spring alone gives 300 g.
    let force = slide.spring_stiffness * (model.bumper_trigger + slide.spring_reference);
    assert!((force - grams(420.0 - 120.0)).abs() < 0.01, "{force} N");
}

/// The dust bin's lip follows the round rear of the robot, as photographs of
/// a K10+ and its drawing show it: nothing of it stands outside the shell,
/// 124 mm round the middle, where it alone would meet a station's bay.
#[test]
fn the_rear_lip_stays_inside_the_round_shell() {
    let model = k10_plus();
    let lip: Vec<_> = model.links[0]
        .collisions
        .iter()
        .filter(|c| c.name.starts_with("rear_lip"))
        .collect();
    assert!(!lip.is_empty());
    let (mut widest, mut lowest, mut rearmost) = (0.0_f64, f64::MAX, f64::MAX);
    for piece in lip {
        let Shape::Box { size } = piece.shape else {
            panic!("{}: not a box", piece.name)
        };
        let turned = crate::description::rotation(piece.pose);
        for corner in 0..8 {
            let local: [f64; 3] =
                std::array::from_fn(|i| if corner >> i & 1 == 0 { -0.5 } else { 0.5 } * size[i]);
            let at: [f64; 3] = std::array::from_fn(|i| {
                piece.pose[i] + (0..3).map(|j| turned[i][j] * local[j]).sum::<f64>()
            });
            let radius = at[0].hypot(at[1]);
            assert!(
                radius < 0.123,
                "{}: a corner {:.1} mm from the middle",
                piece.name,
                radius * 1e3
            );
            (widest, lowest, rearmost) = (
                widest.max(2.0 * at[1].abs()),
                lowest.min(at[2]),
                rearmost.min(at[0]),
            );
        }
    }
    // As measured: 105 mm wide, its lowest edge 9 mm up, about 120 mm behind the axle.
    assert!(
        (widest - 0.105).abs() < 1e-6
            && (lowest - 0.009).abs() < 2e-4
            && (rearmost + 0.120).abs() < 5e-4,
        "{widest} {lowest} {rearmost}"
    );
}

/// The robot in front of its station, tail to the bay: `x` and `y` from the
/// station's origin, m, and its heading off the station's axis, degrees.
fn before_its_station(x: f64, y: f64, degrees: f64) -> (Dynamics, crate::dock::Dock) {
    let text = include_str!("../../../../../../robots/k10-plus/robot.sdf");
    let robot = crate::description::Robot::parse(text).unwrap();
    let spec = crate::dock::fixture([0.; 3]);
    let dock = crate::dock::Dock::load_for(&spec, rapier3d_f64::prelude::Pose::IDENTITY, &robot)
        .unwrap()
        .unwrap();
    let mut d = Dynamics::new(&k10_plus(), 0.68);
    d.add_dock(&dock, 0.5);
    d.place(x, y, degrees.to_radians());
    (d, dock)
}

/// Whether the robot's bars press the station's springs within their stroke.
fn seated(d: &Dynamics, dock: &crate::dock::Dock) -> bool {
    let s = d.state();
    let pose = [s.axle[0], s.axle[1], s.attitude[2]];
    dock.seated(&crate::physics::protocol::Body {
        pose,
        z: s.axle[2],
        roll: s.attitude[0],
        pitch: s.attitude[1],
        ..Default::default()
    })
}

/// Backing into the bay, the robot comes to rest on the station's mouth with
/// its bars on the springs, and stays there while its wheels push on: a
/// program that is late to stop them does not drive the springs past their
/// stroke.
#[test]
fn backing_into_its_bay_it_rests_seated_while_the_wheels_push() {
    for (y, degrees) in [(0., 0.), (0.004, 0.), (0., 2.)] {
        let (mut d, dock) = before_its_station(0.295, y, degrees);
        run(&mut d, 0.5, [0.; 2]);
        assert!(!seated(&d, &dock));
        run(&mut d, 2.5, [-0.5; 2]);
        for _ in 0..(0.5 * RATE) as usize {
            d.step_powered([-0.5; 2], 15.5);
            let s = d.state();
            assert!(
                seated(&d, &dock),
                "{y} m aside, {degrees} degrees: at x {:.1} mm, {:.1} degrees",
                s.axle[0] * 1e3,
                s.attitude[2].to_degrees()
            );
        }
    }
}
