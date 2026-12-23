// SPDX-License-Identifier: Apache-2.0
use super::*;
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
        robot::Robot::parse(include_str!("../../../../robots/s6-pure/robot.sdf")).unwrap();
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
    let mut ir = Infrared::new(&dock);
    let mut mcu = Mcu::default();
    mcu.init();
    ir.idle(&mcu);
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
        ir.drive(&mcu, t * us);
        assert_eq!(ir.pins.map(|[p, n]| mcu.gpio_read_input(p, n)), expected);
        assert!(ir.next.unwrap() > t * us);
    }
    let ends = 42500 * us;
    ir.receive([0; 3]);
    ir.drive(&mcu, 40001 * us);
    assert_eq!(ir.next, Some(ends));
    ir.drive(&mcu, ends - 1);
    assert_eq!(
        ir.pins.map(|[p, n]| mcu.gpio_read_input(p, n)),
        [true, false, false]
    );
    ir.drive(&mcu, ends);
    assert!(ir.high.into_iter().all(|v| v));
    // Entering an illuminated sector midway through a zero must not
    // create a short false pulse either.
    ir.drive(&mcu, 44000 * us);
    ir.receive([2; 3]);
    ir.drive(&mcu, 44500 * us);
    assert_eq!(ir.high, [true; 3]);
    assert_eq!(ir.next, Some(48000 * us));
    ir.drive(&mcu, 48000 * us);
    assert_eq!(ir.high, [false; 3]);
    assert_eq!(ir.next, Some(49000 * us));
    ir.receive([0; 3]);
    ir.drive(&mcu, 49000 * us - 1);
    assert_eq!(ir.high, [false; 3]);
    ir.drive(&mcu, 49000 * us);
    assert_eq!(ir.high, [true; 3]);
}

#[test]
fn attaching_mid_bit_waits_for_a_real_falling_edge() {
    let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY)
        .unwrap()
        .unwrap();
    let mut ir = Infrared::unlit();
    let mut mcu = Mcu::default();
    mcu.init();
    ir.idle(&mcu);
    ir.drive(&mcu, 0);
    assert!(!ir.active() && ir.next.is_none());
    ir.configure(&dock);
    ir.receive([1; 3]);
    ir.drive(&mcu, crate::tick::PER_MS);
    assert!(ir.active());
    assert_eq!(ir.high, [true; 3]);
    assert_eq!(ir.next, Some(4 * crate::tick::PER_MS));
    ir.drive(&mcu, 4 * crate::tick::PER_MS);
    assert_eq!(ir.high, [false; 3]);
    ir.configure(&dock);
    ir.receive([0; 3]);
    ir.drive(&mcu, 4 * crate::tick::PER_MS + 1);
    assert_eq!(ir.high, [false; 3]);
    ir.drive(&mcu, 5 * crate::tick::PER_MS);
    assert_eq!(ir.high, [true; 3]);
}

#[test]
fn pilot_requires_unbroken_contact_and_gate_for_load() {
    let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY).unwrap().unwrap();
    let mut mcu = Mcu::default();
    mcu.init();
    let mut b = Board::new(robot::s50().charging.as_ref().unwrap().power.clone());
    b.connect(&mcu, 0);
    b.place(&mcu, Some(&dock));
    let voltage = [true, true];
    let current = [true, false];
    let mut sample = |ms, seated| {
        b.seated = seated;
        b.sample(&mcu, ms * crate::tick::PER_MS, 0.);
        (
            mcu.gpio_read_input(4, 3),
            b.battery.mux(voltage, false).unwrap(),
            b.battery.mux(current, false).unwrap(),
        )
    };
    let pilot = (false, 1303, 0); // 4.2 V / 4 on the 3.3 V ADC
    assert_eq!(sample(0, true), pilot);
    assert_eq!(sample(149, true), pilot);
    assert_eq!(sample(150, false), (false, 0, 0));
    assert_eq!(sample(160, true), pilot);
    assert_eq!(sample(309, true), pilot);
    assert_eq!(sample(310, true), (true, 4095, 0));
    // Opening the physical circuit removes the detector voltage too.
    assert_eq!(sample(311, false), (false, 0, 0));
}

#[test]
fn mcu_reset_preserves_elapsed_time_on_the_external_dock() {
    let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY).unwrap().unwrap();
    let mut mcu = Mcu::default();
    mcu.init();
    let mut b = Board::new(robot::s50().charging.as_ref().unwrap().power.clone());
    b.connect(&mcu, 0);
    b.place(&mcu, Some(&dock));
    b.seated = true;
    b.sample(&mcu, 10 * crate::tick::PER_MS, 0.);
    b.retain(&mcu);
    mcu.init();
    b.connect(&mcu, 110 * crate::tick::PER_MS);
    assert_eq!(b.battery.mux([true, true], false), Some(1303));
    assert!(!mcu.gpio_read_input(4, 3));
    b.sample(&mcu, 160 * crate::tick::PER_MS, 0.);
    assert!(mcu.gpio_read_input(4, 3));
    assert_eq!(b.battery.mux([true, false], false), Some(0));
}

#[test]
fn no_pilot_or_no_divider_preserves_direct_supply() {
    let mut dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY).unwrap().unwrap();
    let mut mcu = Mcu::default();
    mcu.init();
    for legacy_dock in [false, true] {
        let mut cfg = robot::s50().charging.as_ref().unwrap().power.clone();
        if legacy_dock {
            dock.pilot = None;
        } else {
            cfg.pilot_divider = None;
        }
        let mut b = Board::new(cfg);
        b.place(&mcu, Some(&dock));
        b.seated = true;
        b.sample(&mcu, 0, 0.);
        assert!(mcu.gpio_read_input(4, 3));
        assert_eq!(b.battery.mux([true, true], false), Some(4095));
        assert!(b.battery.mux([true, false], false).unwrap() > 0);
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
fn backup_tests_preserve_dr_and_subsecond_phase_only_on_warm_reset() {
    let cfg = robot::s50().charging.as_ref().unwrap().power.clone();
    let initial = cfg.rtc_epoch;
    let mut board = Board::new(cfg.clone());
    let mut mcu = Mcu::default();
    mcu.init();
    board.connect(&mcu, 0);
    let count = |m: &Mcu| (m.periph_read(0x4000_2818, 2) << 16) | m.periph_read(0x4000_281c, 2);
    mcu.periph_write(0x4002_101c, 4, 3 << 27);
    mcu.periph_write(0x420e_0020, 4, 1);
    for id in 1..=7 {
        mcu.periph_write(0x4000_6c00 + 4 * id, 2, 0x2300 + id);
    }
    mcu.step_batch(10 * 72_000_000 + 35_999_999);
    assert_eq!(count(&mcu), initial + 10);
    board.retain(&mcu);
    mcu.init();
    board.connect(&mcu, 755_999_999);
    for id in 1..=7 {
        assert_eq!(mcu.periph_read(0x4000_6c00 + 4 * id, 2), 0x2300 + id);
    }
    mcu.step_batch(36_000_000);
    assert_eq!(count(&mcu), initial + 10);
    mcu.step_batch(1);
    assert_eq!(count(&mcu), initial + 11);
    mcu.init();
    Board::new(cfg).connect(&mcu, 0);
    assert_eq!(count(&mcu), initial);
    assert_eq!(mcu.periph_read(0x4000_6c08, 2), 0);
}

#[test]
fn backup_tests_watchdog_uses_virtual_seconds_even_on_hsi() {
    let mut mcu = Mcu::default();
    mcu.init();
    Board::new(robot::s50().charging.as_ref().unwrap().power.clone()).connect(&mcu, 0);
    let kr = 0x4000_3000;
    mcu.periph_write(kr, 2, 0x5555);
    mcu.periph_write(kr + 4, 2, 6);
    mcu.periph_write(kr + 8, 2, 4095);
    mcu.periph_write(kr, 2, 0xcccc);
    assert_eq!(mcu.step_batch(1_887_436_800 - 1), 0); // 26.2144 s at 72 MHz
    assert_eq!(mcu.step_batch(1), 1);
}

#[test]
fn backup_calendar_runs_at_virtual_seconds_and_survives_reset() {
    let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY)
        .unwrap()
        .unwrap();
    let mut board = Board::new(robot::s50().charging.as_ref().unwrap().power.clone());
    let mut mcu = Mcu::default();
    mcu.init();
    board.connect(&mcu, 0);
    board.place(&mcu, Some(&dock));
    let initial = board.battery.cfg.rtc_epoch;
    let calendar = |m: &Mcu| (m.periph_read(0x4000_2818, 2) << 16) | m.periph_read(0x4000_281c, 2);
    for _ in 0..1000 {
        mcu.step_batch(crate::tick::PER_MS as u32);
    }
    board.retain(&mcu);
    assert_eq!(calendar(&mcu), initial + 1);
    mcu.init();
    board.connect(&mcu, 1000 * crate::tick::PER_MS);
    board.retain(&mcu);
    board.sample(&mcu, 1000 * crate::tick::PER_MS, 0.);
    assert_eq!(calendar(&mcu), initial + 1);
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
