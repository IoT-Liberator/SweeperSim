// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::sensors::battery::ChargeLimits;
use std::f64::consts::PI;

#[test]
fn only_a_level_nose_in_pair_closes_both_contacts() {
    let dock = Dock::load(&fixture([1., 2., PI / 2.]), Pose::IDENTITY)
        .unwrap()
        .unwrap();
    let body = Body {
        pose: [1., 2.232, -PI / 2.],
        ..Default::default()
    };
    assert!(dock.seated(&body));
    for (x, y, yaw) in [
        (1.08, 2.232, -PI / 2.),
        (1., 2.26, -PI / 2.),
        (1., 2.232, PI / 2.),
        (1., 2.232, -1.3),
    ] {
        assert!(!dock.seated(&Body {
            pose: [x, y, yaw],
            ..body
        }));
    }
    assert!(!dock.seated(&Body { z: 0.02, ..body }));
    assert!(!dock.seated(&Body { roll: 0.25, ..body }));
    assert!(Dock::load(&GroundSpec::default(), Pose::IDENTITY)
        .unwrap()
        .is_none());
}

#[test]
fn each_pad_needs_area_within_the_compressed_stroke() {
    let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY)
        .unwrap()
        .unwrap();
    let seated = |x, y, z| {
        dock.seated(&Body {
            pose: [x, y, PI],
            z,
            ..Body::default()
        })
    };
    assert!(seated(0.247, 0., 0.001)); // 4 x 12 mm
    assert!(!seated(0.249, 0., 0.001)); // still overlaps by 2 x 12 mm
    assert!(!seated(0.247, 0.010, 0.001)); // only a 4 x 4 mm corner
    assert!(seated(0.232, 0., 0.0039));
    assert!(!seated(0.232, 0., 0.0041)); // insufficient compression
    assert!(!seated(0.232, 0., -0.0011)); // beyond full stroke
}

#[test]
fn a_station_is_only_a_body_for_a_robot_without_charging() {
    let robot =
        description::Robot::parse(include_str!("../../../../robots/s6-pure/robot.sdf")).unwrap();
    let station = Dock::load_for(&fixture([0.; 3]), Pose::IDENTITY, &robot)
        .unwrap()
        .unwrap();
    // Where an S50 would be seated.
    assert!(!station.seated(&Body {
        pose: [0.232, 0., PI],
        ..Body::default()
    }));
    assert!(
        Dock::load_for(&GroundSpec::default(), Pose::IDENTITY, &robot)
            .unwrap()
            .is_none()
    );
}

#[test]
fn ir_envelopes_use_virtual_edges_and_dark_receivers_stay_high() {
    let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY)
        .unwrap()
        .unwrap();
    let mut ir = Infrared::lit_by(&dock);
    ir.receive([1, 3, 2]);
    let us = crate::tick::PER_MS / 1000;
    for (t, expected) in [
        (0, [false, false, true]),
        (2500, [true; 3]),
        (4000, [false, false, true]),
        (5000, [true; 3]),
        (28000, [false, false, true]),
        (30500, [true; 3]),
        (40000, [true, false, false]),
    ] {
        ir.drive(t * us);
        assert_eq!(ir.high, expected);
        assert!(ir.next.unwrap() > t * us);
    }
    let ends = 42500 * us;
    ir.receive([0; 3]);
    ir.drive(40001 * us);
    assert_eq!(ir.next, Some(ends));
    ir.drive(ends - 1);
    assert_eq!(
        ir.high,
        [true, false, false]
    );
    ir.drive(ends);
    assert!(ir.high.into_iter().all(|v| v));
    // Entering an illuminated sector midway through a zero must not
    // create a short false pulse either.
    ir.drive(44000 * us);
    ir.receive([2; 3]);
    ir.drive(44500 * us);
    assert_eq!(ir.high, [true; 3]);
    assert_eq!(ir.next, Some(48000 * us));
    ir.drive(48000 * us);
    assert_eq!(ir.high, [false; 3]);
    assert_eq!(ir.next, Some(49000 * us));
    ir.receive([0; 3]);
    ir.drive(49000 * us - 1);
    assert_eq!(ir.high, [false; 3]);
    ir.drive(49000 * us);
    assert_eq!(ir.high, [true; 3]);
}

#[test]
fn attaching_mid_bit_waits_for_a_real_falling_edge() {
    let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY)
        .unwrap()
        .unwrap();
    let mut ir = Infrared::new();
    ir.idle();
    ir.drive(0);
    assert!(!ir.active() && ir.next.is_none());
    ir.configure(&dock);
    ir.receive([1; 3]);
    ir.drive(crate::tick::PER_MS);
    assert!(ir.active());
    assert_eq!(ir.high, [true; 3]);
    assert_eq!(ir.next, Some(4 * crate::tick::PER_MS));
    ir.drive(4 * crate::tick::PER_MS);
    assert_eq!(ir.high, [false; 3]);
    ir.configure(&dock);
    ir.receive([0; 3]);
    ir.drive(4 * crate::tick::PER_MS + 1);
    assert_eq!(ir.high, [false; 3]);
    ir.drive(5 * crate::tick::PER_MS);
    assert_eq!(ir.high, [true; 3]);
}

#[test]
fn no_pilot_or_no_divider_preserves_direct_supply() {
    let mut dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY).unwrap().unwrap();
    for legacy_dock in [false, true] {
        let mut cfg = description::s50().charging.as_ref().unwrap().power.clone();
        if legacy_dock {
            dock.pilot = None;
        } else {
            cfg.pilot_divider = None;
        }
        let mut b = Charging::new(cfg);
        b.place(Some(&dock));
        b.seated = true;
        let limits = ChargeLimits { charge_a: 1.5, voltage_v: 16.480, input_a: None };
        assert!(b.sample(0, 0., limits, false));
        assert_eq!((b.battery.detector_v, b.battery.input_v), (None, 20.0));
        assert!(b.battery.input_a > 0.);
    }
}

#[test]
fn pilot_is_optional_and_below_the_rated_supply() {
    let parse = |pilot: &str| {
        let xml = format!(r#"<model xmlns:sim="urn:iot-liberator:sim">{pilot}</model>"#);
        let doc = roxmltree::Document::parse(&xml).unwrap();
        Pilot::parse(doc.root_element(), 20.)
    };
    assert!(parse("").unwrap().is_none());
    for pair in ["0 150", "20 150", "4.2 0", "4.2 -1", "4.2 0.1", "4.2 NaN"] {
        assert!(parse(&format!("<sim:pilot>{pair}</sim:pilot>")).is_err());
    }
}

#[test]
fn dock_pose_and_filename_survive_the_scene_command() {
    let mut spec = fixture([1., -2., PI]);
    spec.dock.as_mut().unwrap().file = "a room/base,one.sdf".into();
    let command = format!("lidar 1 1 1 0 0 0 .{}", spec.words().unwrap());
    let (_, read) = GroundSpec::split(&command).unwrap();
    assert_eq!(spec, read);
    assert!(GroundSpec::split("lidar 1 1 1 0 0 0 . dock=1,2,NaN,x").is_err());
}

#[test]
fn a_robot_backs_onto_the_station_of_its_own() {
    let robot =
        description::Robot::parse(include_str!("../../../../robots/k10-plus/robot.sdf")).unwrap();
    // The scene names the S50's station: the K10+ meets its own there.
    let station = Dock::load_for(&fixture([1., 2., PI / 2.]), Pose::IDENTITY, &robot)
        .unwrap()
        .unwrap();
    assert_eq!(station.supply, [24., 1.5]);
    let at = |y, yaw| Body {
        pose: [1., y, yaw],
        ..Body::default()
    };
    assert!(station.seated(&at(2.2095, PI / 2.)));
    assert!(!station.seated(&at(2.2095, -PI / 2.)));
    assert!(!station.seated(&at(2.24, PI / 2.)));
    // Upright bars also meet with the body tilted back onto its castor.
    assert!(station.seated(&Body {
        z: 0.0018,
        pitch: 0.024,
        ..at(2.2095, PI / 2.)
    }));
}
