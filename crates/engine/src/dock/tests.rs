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
    assert_eq!(ir.high, [true, false, false]);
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
    let mut dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY)
        .unwrap()
        .unwrap();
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
        let limits = ChargeLimits {
            charge_a: 1.5,
            voltage_v: 16.480,
            input_a: None,
        };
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
    assert!(station.seated(&at(2.2795, PI / 2.)));
    assert!(!station.seated(&at(2.2795, -PI / 2.)));
    assert!(!station.seated(&at(2.31, PI / 2.)));
    // Upright bars also meet with the body tilted back onto its castor.
    assert!(station.seated(&Body {
        z: 0.0018,
        pitch: 0.024,
        ..at(2.2795, PI / 2.)
    }));
}

/// The K10+'s station, standing at the origin, and the robot it serves.
fn k10_station() -> (Dock, std::sync::Arc<description::Robot>) {
    let text = include_str!("../../../../robots/k10-plus/robot.sdf");
    let robot = std::sync::Arc::new(description::Robot::parse(text).unwrap());
    let station = Dock::load_for(&fixture([0.; 3]), Pose::IDENTITY, &robot)
        .unwrap()
        .unwrap();
    (station, robot)
}

/// The K10+ backs into a round bay, which is what its scanner sees of the
/// station: deeper along the middle than at the sides, and clear of the shell
/// of the seated robot.
#[test]
fn the_k10_station_is_hollow_round_the_seated_robot() {
    let (station, _) = k10_station();
    // How far out from the station's origin the first wall is, along a level
    // ray towards the station at the height of the scanner.
    let ray = |from: [f64; 2], towards: [f64; 2]| {
        use rapier3d_f64::prelude::{Cuboid, Ray, RayCast, Vector};
        let ray = Ray::new(
            [from[0], from[1], 0.083].into(),
            [towards[0], towards[1], 0.].into(),
        );
        let walls = station.walls.iter();
        let hits = walls.filter_map(|b| {
            Cuboid::new(Vector::from(b.size) * 0.5).cast_ray(&b.pose, &ray, 2., true)
        });
        hits.fold(f64::INFINITY, f64::min)
    };
    for (y, depth) in [(0., 0.144), (0.05, 0.154), (0.1, 0.189)] {
        for y in [y, -y] {
            let found = 1. - ray([1., y], [-1., 0.]);
            assert!((found - depth).abs() < 0.002, "at {y} m aside: {found}");
        }
    }
    // The robot's shell, 124 mm round its middle, seated 278.6 mm out.
    for degrees in 90..=270 {
        let (sin, cos) = f64::from(degrees).to_radians().sin_cos();
        let clear = ray([0.2786, 0.], [cos, sin]) - 0.124;
        assert!(clear > 0.005, "{degrees} degrees: {clear} m to the wall");
    }
}

/// The K10+ station's emitters, as bits of a mask.
const CL: u8 = 1;
const CR: u8 = 2;
const L: u8 = 4;
const R: u8 = 8;

#[test]
fn emitters_that_send_together_reach_a_receiver_as_one_frame() {
    let (station, _) = k10_station();
    let step = 700 * (crate::tick::PER_MS / 1000);
    // Which of the eight cells of a frame each emitter makes long.
    let long_cell = [(L, 3), (R, 4), (CL, 5), (CR, 6)];
    for mask in 0..16u8 {
        let mut ir = Infrared::lit_by(&station);
        ir.receive([mask; 3]);
        // One frame and its pause, looked at once a step.
        let mut levels = Vec::new();
        for at in 0..140 {
            ir.drive(at * step);
            levels.push(ir.high);
        }
        let mut expected = vec![[true; 3]; 140];
        for cell in 0..8 {
            let long = long_cell
                .iter()
                .any(|&(emitter, at)| mask & emitter != 0 && at == cell);
            let low = if mask == 0 {
                0
            } else if long {
                4
            } else {
                1
            };
            expected[cell * 5..][..low].fill([false; 3]);
        }
        assert_eq!(levels, expected, "emitters {mask:04b}");
    }
}

#[test]
fn receivers_that_see_different_emitters_end_their_pulses_each_at_its_time() {
    let (station, _) = k10_station();
    let step = 700 * (crate::tick::PER_MS / 1000);
    let mut ir = Infrared::lit_by(&station);
    ir.receive([L, CL, 0]);
    // Cell 3 is long for L and short for CL.
    ir.drive(15 * step);
    assert_eq!(ir.high, [false, false, true]);
    assert_eq!(ir.next, Some(16 * step));
    ir.drive(16 * step);
    assert_eq!(ir.high, [false, true, true]);
    assert_eq!(ir.next, Some(19 * step));
    ir.drive(19 * step);
    assert_eq!(ir.high, [true; 3]);
    assert_eq!(ir.next, Some(20 * step));
}

/// What the K10+'s receivers see with the robot's centre at `x`, `y` of its
/// station's frame, heading `yaw`.
fn k10_sees(x: f64, y: f64, yaw: f64) -> [u8; 3] {
    let (station, robot) = k10_station();
    let receivers = robot.charging.as_ref().unwrap().receivers.clone();
    let scene = crate::sensors::lidar::Lidar::new(
        100,
        100,
        0.05,
        &".".repeat(10000),
        [2.5, 2.5, 0.],
        0,
        [0.; 3],
    )
    .unwrap();
    let body = Body {
        pose: [
            x - robot.shell_x * yaw.cos(),
            y - robot.shell_x * yaw.sin(),
            yaw,
        ],
        ..Body::default()
    };
    station
        .beacon
        .as_ref()
        .unwrap()
        .visible(0, &receivers, &body, &scene)
}

/// Crossing in front of the station, each front receiver goes through the
/// seven zones its software steers by, L on the left of a robot that faces it.
#[test]
fn a_robot_crossing_in_front_of_the_k10_station_sees_the_zones_in_order() {
    for x in [0.35, 0.5, 0.8] {
        // The front receivers, ahead of the centre and to one side of it.
        for (receiver, left_of_centre) in [(0, 0.015), (2, -0.015)] {
            // Across 17 degrees to each side of the emitters, a millimetre a step.
            let half = (300. * (x - 0.121 - 0.145)) as i32;
            let mut zones: Vec<u8> = Vec::new();
            for millimetres in -half..=half {
                // The robot faces the station: its left is the station's -Y.
                let y = f64::from(millimetres) / 1000. + left_of_centre;
                let mask = k10_sees(x, y, PI)[receiver];
                if zones.last() != Some(&mask) {
                    zones.push(mask);
                }
            }
            let order = [L, L | CL, CL, CL | CR, CR, CR | R, R];
            assert_eq!(zones, order, "at {x} m, receiver {receiver}");
        }
    }
}

#[test]
fn each_k10_receiver_sees_only_what_lies_in_its_field() {
    let [left, side, right] = k10_sees(0.45, 0., PI);
    assert!(
        left != 0 && right != 0 && side == 0,
        "facing the station: {left} {side} {right}"
    );
    assert_eq!(k10_sees(0.45, 0., 0.), [0; 3], "back to the station");
    // Turned so that the slot on its right faces the station.
    let [left, side, right] = k10_sees(0.45, 0., -PI + 1.151917);
    assert!(
        left == 0 && side != 0 && right == 0,
        "side on: {left} {side} {right}"
    );
    assert_eq!(
        k10_sees(0.45, 0., PI / 2.),
        [0; 3],
        "left side to the station"
    );
}
