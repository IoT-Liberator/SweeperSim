// SPDX-License-Identifier: Apache-2.0
//! The turntable and the frames the board's scanner port carries.

use super::super::*;
use crate::sensors::lidar::{LDS_DATA_RPM, LDS_NOMINAL_RPM};

#[test]
fn the_board_refuses_a_scanner_that_is_not_360_bins() {
    let sensor = |bins| crate::sensors::lidar::Sensor {
        bins,
        ..crate::sensors::lidar::Sensor::REFERENCE
    };
    assert_eq!(check_scanner(&sensor(360), "m"), Ok(()));
    assert_eq!(
        check_scanner(&sensor(400), "switchbot_k10_plus").unwrap_err(),
        Error::refused("the R16 board's LDS wire format addresses 360 samples per turn; model switchbot_k10_plus has 400")
    );
}

fn ray(bin: u64, distance: f64) -> RaySample {
    RaySample {
        tick: bin,
        bin,
        origin: [0.0; 3],
        end: [0.0; 3],
        distance,
        bend: Default::default(),
        blocked: false,
    }
}

#[test]
fn cap_holes_keep_lds_slots_checksums_and_observer_ticks() {
    let robot = crate::description::resolve_value("roborock_s50")
        .unwrap()
        .robot;
    let mut lidar = crate::sensors::lidar::Lidar::new(
        5,
        5,
        1.,
        "######...##...##...######",
        [2.5, 2.5, 0.],
        0,
        [0.; 3],
    )
    .unwrap()
    .with_sensor(robot.scanner())
    .with_ground_for(&crate::scene::geometry_files::GroundSpec::default(), &robot)
    .unwrap();
    let mut scene = Scene::new();
    scene.keep_ticks = true;
    scene.spindle.rpm = 300.;
    lidar.set_table(scene.table());
    lidar.advance(28_800_000, |_| {
        crate::sensors::lidar::Placement::level([0.; 3], 0.031)
    });
    let (_, rays) = lidar.take_delta();
    assert_eq!(rays.len(), 720);
    for batch in rays.chunks(7) {
        scene.ingest(batch, true);
    }
    assert_eq!(
        (scene.sent, scene.skipped, scene.frames.len()),
        (180, 0, 180 * 22)
    );
    let mut blocked = 0;
    for (frame, raw) in scene.frames.make_contiguous().chunks_exact(22).enumerate() {
        let packet = crate::slam::Packet::decode(raw.try_into().unwrap()).unwrap();
        assert_eq!(usize::from(packet.slot), frame % 90);
        for (i, sample) in packet.samples.iter().enumerate() {
            let ordinal = frame * 4 + i;
            let bin = ordinal % 360;
            assert_eq!(
                scene.sent_ticks[frame][i] as u64,
                40_000 * (ordinal as u64 + 1)
            );
            if matches!(bin, 99..=105 | 223..=230 | 350..=355) {
                blocked += 1;
                assert_eq!(
                    (sample.flags, sample.distance_mm, sample.strength),
                    (2, 32, 0)
                );
                assert_eq!(rays[ordinal].distance, 0.);
            } else {
                assert_eq!(sample.flags, 0);
                assert!(sample.distance_mm > 1000 && sample.strength > 0);
            }
        }
    }
    assert_eq!(blocked, 42);
    assert_eq!(scene.scan.len(), 360);
    assert_eq!(scene.scan.values().filter(|r| r.distance == 0.).count(), 21);
    assert_eq!(scene.scan[&355].tick, rays[715].tick);
    let observer = report_lines::line(&Report::Scan(scene.take_scan()));
    assert_eq!(observer.matches(",0]").count(), 21);
}

#[test]
fn lds_frame_is_encoded_byte_for_byte() {
    // Half-millimetre ties round to even; no return and 16384 mm are invalid.
    let four = [
        ray(8, 1.2345),
        ray(9, 0.0025),
        ray(10, 0.0),
        ray(11, 16.384),
    ];
    assert_eq!(
        encode_lds(&four, 300.0),
        [250, 162, 0, 75, 210, 4, 120, 0, 2, 0, 120, 0, 0, 128, 0, 0, 0, 128, 0, 0, 241, 5]
    );
    let ties = [
        ray(40, 0.0005),
        ray(41, 0.0015),
        ray(42, 16.3835),
        ray(43, 3.14159),
    ];
    assert_eq!(
        encode_lds(&ties, 300.0),
        [250, 170, 0, 75, 0, 128, 0, 0, 2, 0, 120, 0, 0, 128, 0, 0, 70, 12, 120, 0, 142, 24]
    );
    // A misaligned group still describes the slot of its first ray.
    let shifted = [ray(359, 0.5), ray(0, 0.25), ray(1, 0.25), ray(2, 0.25)];
    assert_eq!(
        encode_lds(&shifted, 300.0),
        [250, 249, 0, 75, 0, 128, 0, 0, 0, 128, 0, 0, 0, 128, 0, 0, 244, 1, 120, 0, 133, 125]
    );
}

#[test]
fn scanner_groups_rays_and_keeps_the_newest_bearing() {
    let mut scene = Scene::new();
    scene.spindle.rpm = LDS_NOMINAL_RPM;
    scene.ingest(&[ray(0, 1.0), ray(1, 1.0), ray(2, 1.0)], false);
    assert_eq!((scene.sent, scene.skipped, scene.rays.len()), (0, 0, 3));
    scene.ingest(&[ray(3, 1.0), ray(4, 1.0)], false);
    assert_eq!((scene.sent, scene.skipped, scene.rays.len()), (0, 1, 1));
    scene.ingest(&[ray(5, 1.0), ray(6, 1.0), ray(7, 1.0)], false);
    assert_eq!((scene.sent, scene.skipped), (0, 2));
    let mut newer = ray(1, 2.0);
    newer.tick = 400;
    scene.ingest(&[ray(8, 1.0), ray(9, 1.0), ray(10, 1.0), newer], true);
    assert_eq!(
        (scene.sent, scene.frames.len(), scene.pose_rays),
        (1, 22, 12)
    );
    let text = report_lines::line(&Report::Scan(scene.take_scan()));
    assert!(text.starts_with("SCAN_RAYS [[0,0,"));
    assert!(text.ends_with(",[400,1,0.00000000,0.00000000,0.00000000,0.00000000,2]]"));
    assert_eq!(text.matches("],[").count(), 10);
    assert!(scene.scan.is_empty());
}

#[test]
fn turntable_follows_the_drive_on_ph0() {
    let mut spindle = Spindle::new();
    // Full drive from second 1, as the kernel starts the motor: past
    // 300 rpm within a second.
    spindle.advance(HZ, Some(0.99));
    assert_eq!(
        (spindle.rpm, spindle.scanning(), spindle.driven),
        (0.0, false, true)
    );
    spindle.advance(HZ + HZ / 2, Some(0.99));
    assert!(
        spindle.rpm > 200.0 && spindle.rpm < 300.0,
        "{}",
        spindle.rpm
    );
    spindle.advance(2 * HZ, Some(0.70));
    assert!(spindle.rpm > 300.0, "{}", spindle.rpm);
    spindle.advance(60 * HZ, Some(0.2));
    assert!(
        (spindle.rpm - LDS_NOMINAL_RPM).abs() < 1e-6,
        "{}",
        spindle.rpm
    );
    // Too little drive to turn, and the pin released: the table runs down.
    spindle.advance(120 * HZ, Some(0.70));
    assert_eq!(spindle.rpm, 0.0);
    spindle.advance(121 * HZ, None);
    assert!(spindle.rpm > 200.0 && !spindle.driven, "{}", spindle.rpm);
    spindle.advance(122 * HZ, None);
    assert!(
        spindle.rpm > 0.0 && spindle.rpm < LDS_DATA_RPM + 5.0,
        "{}",
        spindle.rpm
    );
    spindle.advance(140 * HZ, None);
    assert_eq!(spindle.rpm, 0.0);
}

#[test]
fn scanner_sends_only_while_the_turntable_turns() {
    let slot = |n: u64| {
        [
            ray(4 * n, 1.0),
            ray(4 * n + 1, 1.0),
            ray(4 * n + 2, 1.0),
            ray(4 * n + 3, 1.0),
        ]
    };
    let mut scene = Scene::new();
    scene.ingest(&slot(0), true);
    assert_eq!(
        (scene.sent, scene.skipped, scene.pose_rays, scene.scan.len()),
        (0, 0, 0, 0)
    );

    // Half speed: every second slot of the sweep, stamped with that speed.
    scene.spindle.rpm = 150.0;
    for n in 0..8 {
        scene.ingest(&slot(n), true);
    }
    assert_eq!((scene.sent, scene.skipped, scene.pose_rays), (4, 4, 32));
    assert_eq!(scene.frames.len(), 4 * 22);
    assert_eq!(
        &scene.frames.make_contiguous()[..4],
        &[250, 161, 0x80, 0x25]
    );

    // At speed every slot goes out; a faster table cannot send more.
    scene.frames.clear();
    scene.spindle.rpm = 301.0;
    for n in 8..12 {
        scene.ingest(&slot(n), true);
    }
    scene.spindle.rpm = 400.0;
    for n in 12..16 {
        scene.ingest(&slot(n), true);
    }
    assert_eq!((scene.sent, scene.skipped), (12, 4));

    // A sweep that resumes inside a slot waits for the next one.
    scene.spindle.rpm = 0.0;
    scene.ingest(&slot(16), true);
    scene.spindle.rpm = 300.0;
    scene.ingest(&[ray(70, 1.0), ray(71, 1.0), ray(72, 1.0)], true);
    assert_eq!((scene.sent, scene.rays.len()), (12, 1));
}

#[test]
fn turntable_changes_are_worded_once() {
    let mut scene = Scene::new();
    assert_eq!(spin(&mut scene, HZ, None), ["LDS_DATA off t=1.000 rpm=0.0"]);
    assert!(spin(&mut scene, HZ + 1, None).is_empty());
    assert_eq!(
        spin(&mut scene, 2 * HZ, Some(0.99)),
        ["LDS_MOTOR on t=2.000 drive=0.990"]
    );
    let lines = spin(&mut scene, 3 * HZ, Some(0.99));
    assert_eq!(lines.len(), 2, "{lines:?}");
    assert!(lines[0].starts_with("LDS_DATA on t=3.000 rpm="));
    assert!(lines[1].starts_with("LDS_SPEED t=3.000 rpm="));
    assert!(spin(&mut scene, 3 * HZ + HZ / 2, Some(0.99)).is_empty());
    assert_eq!(spin(&mut scene, 4 * HZ, Some(0.99)).len(), 1);
    let lines = spin(&mut scene, 4 * HZ + 1, None);
    assert_eq!(lines.len(), 1, "{lines:?}");
    assert!(lines[0].starts_with("LDS_MOTOR off t=4.000 rpm="));
    let lines = spin(&mut scene, 30 * HZ, None);
    assert_eq!(lines, ["LDS_DATA off t=30.000 rpm=0.0"]);
}

fn spin(scene: &mut Scene, now: u64, drive: Option<f64>) -> Vec<String> {
    scene
        .spin(now, drive)
        .iter()
        .map(report_lines::line)
        .collect()
}
