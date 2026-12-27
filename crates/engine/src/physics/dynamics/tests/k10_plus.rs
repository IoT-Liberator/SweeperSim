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
    assert!(s.suspension.iter().all(|q| q.abs() < 1e-4), "{:?} m", s.suspension);
    let still = held_still(&mut d, &model, 0.0, 2.0);
    let creep = still.moved / 2.0;
    println!("loads {read:.3?} N; jitter {:.1e} m/s, spin {:.1e} rad/s, turned {:.1e} rad, creep {creep:.1e} m/s", still.jitter, still.spin, still.turned);
    assert!(creep < 5e-6 && still.jitter < 1e-4 && still.spin < 1e-4, "{creep} m/s, {} m/s, {} rad/s", still.jitter, still.spin);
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

#[test]
fn the_bumper_switch_clicks_at_3_mm_under_its_measured_force() {
    let model = k10_plus();
    let slide = model.joints.iter().find(|j| j.name == "front_bumper_slide").unwrap();
    assert_eq!((model.bumper_trigger, slide.limits), (0.003, Some([-0.004, 0.0])));
    // Nose down on a kitchen scale the robot reads 420 g at the click: the
    // spring and the bumper's own 120 g, so the spring alone gives 300 g.
    let force = slide.spring_stiffness * (model.bumper_trigger + slide.spring_reference);
    assert!((force - grams(420.0 - 120.0)).abs() < 0.01, "{force} N");
}
