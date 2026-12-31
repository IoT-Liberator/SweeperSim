// SPDX-License-Identifier: Apache-2.0

use super::*;
use crate::sensors::lidar::{LDS_DATA_RPM, LDS_NOMINAL_RPM};

#[test]
fn the_board_refuses_a_scanner_that_is_not_360_bins() {
    let sensor = |bins| crate::sensors::lidar::Sensor { bins, ..crate::sensors::lidar::Sensor::REFERENCE };
    assert_eq!(check_scanner(&sensor(360), "m"), Ok(()));
    assert_eq!(
        check_scanner(&sensor(400), "switchbot_k10_plus").unwrap_err(),
        Error::refused("the R16 board's LDS wire format addresses 360 samples per turn; model switchbot_k10_plus has 400")
    );
}

fn ray(bin: u64, distance: f64) -> RaySample {
    RaySample { tick: bin, bin, origin: [0.0; 3], end: [0.0; 3], distance, bend: Default::default(), blocked: false }
}

#[test]
fn cap_holes_keep_lds_slots_checksums_and_observer_ticks() {
    let robot = crate::description::resolve_value("roborock_s50").unwrap().robot;
    let mut lidar = crate::sensors::lidar::Lidar::new(5, 5, 1., "######...##...##...######",
        [2.5, 2.5, 0.], 0, [0.; 3]).unwrap().with_sensor(robot.scanner())
        .with_ground_for(&crate::scene::geometry_files::GroundSpec::default(), &robot).unwrap();
    let mut scene = Scene::new();
    scene.keep_ticks = true;
    scene.spindle.rpm = 300.;
    lidar.set_table(scene.table());
    lidar.advance(28_800_000, |_| crate::sensors::lidar::Placement::level([0.; 3], 0.031));
    let (_, rays) = lidar.take_delta();
    assert_eq!(rays.len(), 720);
    for batch in rays.chunks(7) { scene.ingest(batch, true); }
    assert_eq!((scene.sent, scene.skipped, scene.frames.len()), (180, 0, 180 * 22));
    let mut blocked = 0;
    for (frame, raw) in scene.frames.make_contiguous().chunks_exact(22).enumerate() {
        let packet = crate::slam::Packet::decode(raw.try_into().unwrap()).unwrap();
        assert_eq!(usize::from(packet.slot), frame % 90);
        for (i, sample) in packet.samples.iter().enumerate() {
            let ordinal = frame * 4 + i;
            let bin = ordinal % 360;
            assert_eq!(scene.sent_ticks[frame][i] as u64, 40_000 * (ordinal as u64 + 1));
            if matches!(bin, 99..=105 | 223..=230 | 350..=355) {
                blocked += 1;
                assert_eq!((sample.flags, sample.distance_mm, sample.strength), (2, 32, 0));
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
    let four = [ray(8, 1.2345), ray(9, 0.0025), ray(10, 0.0), ray(11, 16.384)];
    assert_eq!(
        encode_lds(&four, 300.0),
        [250, 162, 0, 75, 210, 4, 120, 0, 2, 0, 120, 0, 0, 128, 0, 0, 0, 128, 0, 0, 241, 5]
    );
    let ties = [ray(40, 0.0005), ray(41, 0.0015), ray(42, 16.3835), ray(43, 3.14159)];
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
    assert_eq!((scene.sent, scene.frames.len(), scene.pose_rays), (1, 22, 12));
    let text = report_lines::line(&Report::Scan(scene.take_scan()));
    assert!(text.starts_with("SCAN_RAYS [[0,0,"));
    assert!(text.ends_with(",[400,1,0.00000000,0.00000000,0.00000000,0.00000000,2]]"));
    assert_eq!(text.matches("],[").count(), 10);
    assert!(scene.scan.is_empty());
}

#[test]
fn linux_power_and_bus_trace_uses_virtual_time_and_only_when_asked() {
    let mut tap = LinuxTap::default();
    tap.peripheral(20, 14, 3, 3300);
    assert!(tap.held.is_empty());
    tap.on = true;
    tap.peripheral(20, 14, 3, 3300);
    tap.peripheral(40, 13, 0x20, 0x18);
    assert_eq!(
        linux_lines(&mut tap, Some((10, 1000)), 50, true),
        ["LINUX_EVENTS [[1030,14,3,3300],[1090,13,32,24]]"]
    );
}

#[test]
fn linux_serial_events_leave_on_the_mcu_clock_only_when_asked() {
    let mut tap = LinuxTap::default();
    tap.uart0(false, 5, b'A');
    tap.scanner(0, QUANTUM, 0xfa);
    assert!(tap.held.is_empty() && tap.burst.is_none());
    assert!(linux_lines(&mut tap, Some((0, 0)), 1 << 30, true).is_empty());

    tap.on = true;
    tap.uart0(false, 100, b'L');
    tap.uart0(true, 130, 0x0d);
    // Nothing can be put on the MCU's clock before the link opens.
    assert!(linux_lines(&mut tap, None, 1 << 30, true).is_empty());
    // AP tick 200 is MCU tick 1000, and 3 MCU ticks make one AP tick.
    assert_eq!(
        linux_lines(&mut tap, Some((200, 1000)), 1 << 30, false),
        ["LINUX_EVENTS [[700,10,76,0],[790,11,13,0]]"]
    );
    // Not due again until a period or a batch.
    tap.uart0(false, 300, b'x');
    assert!(linux_lines(&mut tap, Some((200, 1000)), 1 << 30, false).is_empty());
    assert_eq!(linux_lines(&mut tap, Some((200, 1000)), 1 << 30, true), ["LINUX_EVENTS [[1300,10,120,0]]"]);
    // Before the MCU existed is tick 0; a channel never goes back.
    let mut tap = LinuxTap { on: true, ..LinuxTap::default() };
    tap.uart0(false, 10, b'a');
    tap.uart0(false, 5, b'b');
    assert_eq!(
        linux_lines(&mut tap, Some((200, 100)), 1 << 30, true),
        ["LINUX_EVENTS [[0,10,97,0],[0,10,98,0]]"]
    );
    tap.uart0(false, 400, b'c');
    tap.uart0(false, 300, b'd');
    assert_eq!(
        linux_lines(&mut tap, Some((200, 100)), 1 << 30, true),
        ["LINUX_EVENTS [[700,10,99,0],[700,10,100,0]]"]
    );
}

#[test]
fn the_scanner_uart_goes_out_in_bursts() {
    let mut tap = LinuxTap { on: true, ..LinuxTap::default() };
    let clock = Some((0, 0));
    // Three bytes in one slice and two in the next are one burst.
    for byte in [0xfa, 1, 2] {
        tap.scanner(1000, QUANTUM, byte);
    }
    for byte in [3, 4] {
        tap.scanner(1000 + QUANTUM, QUANTUM, byte);
    }
    // Still open while a byte may yet come: nothing sent.
    assert!(linux_lines(&mut tap, clock, 1000 + 2 * QUANTUM + QUANTUM, false).is_empty() && tap.burst.is_some());
    // A slice without a byte, then another one: it is complete.
    let end = 1000 + 2 * QUANTUM;
    tap.scanner(end + 5 * QUANTUM, QUANTUM, 0xfa);
    assert_eq!(linux_lines(&mut tap, clock, 1 << 30, true), ["LINUX_EVENTS [[3000,12,250,5],[255000,12,250,1]]"]);
    // A burst holds at most 255 bytes (ticks never go back on a channel).
    for n in 0..300u32 {
        tap.scanner(0, QUANTUM, n as u8);
    }
    assert_eq!(linux_lines(&mut tap, clock, 1 << 30, true), ["LINUX_EVENTS [[255000,12,0,255],[255000,12,255,45]]"]);
    // Lines hold a batch each.
    for n in 0..(2 * TAP_BATCH + 7) as u64 {
        tap.uart0(false, n, 65);
    }
    let lines = linux_lines(&mut tap, clock, 1 << 30, false);
    let events: Vec<usize> = lines.iter().map(|l| l.matches("],[").count() + 1).collect();
    assert_eq!(events, [TAP_BATCH, TAP_BATCH, 7]);
    assert!(lines[0].starts_with("LINUX_EVENTS [[0,10,65,0],[3,10,65,0]"));
}

#[test]
fn mcu_events_leave_in_batches_only_when_asked() {
    let frame = |ticks: u64, events: &[[u64; 4]]| FromMcu {
        ticks,
        events: events.to_vec(),
        ..FromMcu::default()
    };
    let mut tap = Tap::default();
    assert_eq!(said(tap.take(&frame(TAP_PERIOD, &[[5, 2, 0xaa, 0]]))), None);
    assert!(tap.held.is_empty());

    tap.on = true;
    // The first frame is due at once; later ones wait for the period.
    assert_eq!(
        said(tap.take(&frame(TAP_PERIOD, &[[5, 2, 0xaa, 0], [9, 4, 0x80, 0xd1]]))).as_deref(),
        Some("MCU_EVENTS [[5,2,170,0],[9,4,128,209]]")
    );
    assert_eq!(said(tap.take(&frame(TAP_PERIOD + 10, &[[TAP_PERIOD + 3, 6, 1, 0]]))), None);
    assert_eq!(said(tap.take(&frame(2 * TAP_PERIOD - 1, &[]))), None);
    assert_eq!(
        said(tap.take(&frame(2 * TAP_PERIOD, &[[2 * TAP_PERIOD, 7, 0, 0]]))).as_deref(),
        Some("MCU_EVENTS [[1440003,6,1,0],[2880000,7,0,0]]")
    );
    // A full batch does not wait, and a flush hands over the rest.
    let burst: Vec<[u64; 4]> = (0..TAP_BATCH as u64).map(|n| [n, 1, 65, 0]).collect();
    assert!(tap.take(&frame(2 * TAP_PERIOD + 1, &burst)).is_some());
    assert_eq!(said(tap.take(&frame(2 * TAP_PERIOD + 2, &[[7, 3, 1, 0]]))), None);
    assert_eq!(said(tap.flush(0)).as_deref(), Some("MCU_EVENTS [[7,3,1,0]]"));
    assert_eq!(said(tap.flush(0)), None);
    // Keys and bumper switches travel as masks, like any other event.
    assert_eq!(
        said(tap.take(&frame(4 * TAP_PERIOD, &[[3 * TAP_PERIOD, 8, 1, 0], [3 * TAP_PERIOD + 1, 9, 3, 0]]))).as_deref(),
        Some("MCU_EVENTS [[4320000,8,1,0],[4320001,9,3,0]]")
    );
}

#[test]
fn turntable_follows_the_drive_on_ph0() {
    let mut spindle = Spindle::new();
    // Full drive from second 1, as the kernel starts the motor: past
    // 300 rpm within a second.
    spindle.advance(HZ, Some(0.99));
    assert_eq!((spindle.rpm, spindle.scanning(), spindle.driven), (0.0, false, true));
    spindle.advance(HZ + HZ / 2, Some(0.99));
    assert!(spindle.rpm > 200.0 && spindle.rpm < 300.0, "{}", spindle.rpm);
    spindle.advance(2 * HZ, Some(0.70));
    assert!(spindle.rpm > 300.0, "{}", spindle.rpm);
    spindle.advance(60 * HZ, Some(0.2));
    assert!((spindle.rpm - LDS_NOMINAL_RPM).abs() < 1e-6, "{}", spindle.rpm);
    // Too little drive to turn, and the pin released: the table runs down.
    spindle.advance(120 * HZ, Some(0.70));
    assert_eq!(spindle.rpm, 0.0);
    spindle.advance(121 * HZ, None);
    assert!(spindle.rpm > 200.0 && !spindle.driven, "{}", spindle.rpm);
    spindle.advance(122 * HZ, None);
    assert!(spindle.rpm > 0.0 && spindle.rpm < LDS_DATA_RPM + 5.0, "{}", spindle.rpm);
    spindle.advance(140 * HZ, None);
    assert_eq!(spindle.rpm, 0.0);
}

#[test]
fn scanner_sends_only_while_the_turntable_turns() {
    let slot = |n: u64| [ray(4 * n, 1.0), ray(4 * n + 1, 1.0), ray(4 * n + 2, 1.0), ray(4 * n + 3, 1.0)];
    let mut scene = Scene::new();
    scene.ingest(&slot(0), true);
    assert_eq!((scene.sent, scene.skipped, scene.pose_rays, scene.scan.len()), (0, 0, 0, 0));

    // Half speed: every second slot of the sweep, stamped with that speed.
    scene.spindle.rpm = 150.0;
    for n in 0..8 {
        scene.ingest(&slot(n), true);
    }
    assert_eq!((scene.sent, scene.skipped, scene.pose_rays), (4, 4, 32));
    assert_eq!(scene.frames.len(), 4 * 22);
    assert_eq!(&scene.frames.make_contiguous()[..4], &[250, 161, 0x80, 0x25]);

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
    assert_eq!(spin(&mut scene, 2 * HZ, Some(0.99)), ["LDS_MOTOR on t=2.000 drive=0.990"]);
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

#[test]
fn console_filters_follow_the_reference_patterns() {
    assert_eq!(printable(b"\x1b[1;32mok\x1b[0m\r"), "ok");
    assert_eq!(printable(b"a\x00b\x1b[x"), "a\u{fffd}b\u{fffd}[x");
    for line in [
        "Linux version 3.4.39",
        "APP_DONE",
        "[ 1.0] ttyS2 start up",
        "x chassis.so abc load succ",
        "/bin/Provision.sh: not found",
        "robot mode_change to 5",
        "ButtonPressed",
    ] {
        assert!(milestone_line(line), "{line}");
    }
    for line in ["  APP_DONE", "model change", "chassis.so", "plain text"] {
        assert!(!milestone_line(line), "{line}");
    }
    assert!(safe_mcu("Rockrobo board initialization has finished"));
    assert!(!safe_mcu("version key=1234"));
    assert!(!safe_mcu("init at 0x08001234"));
    assert!(safe_mcu("init at 0x0800"));
    assert!(!safe_mcu("nothing relevant"));
}

#[test]
fn processor_uart_serializes_tx_writes_and_keeps_later_idle_gaps() {
    let mut link = Link { wire: Some(0), ..Link::default() };
    let frame = FromMcu { events: vec![[100, 2, 7, 0], [228, 2, 9, 0], [2500, 2, 6, 0]], ..FromMcu::default() };
    link.receive(&frame, 0, &mut |_, _| Ok(())).unwrap();
    for (now, expected) in [(724, None), (725, Some(7)), (1349, None), (1350, Some(9)),
                            (3124, None), (3125, Some(6))] {
        link.mcu_ticks = now;
        assert_eq!(link.next_byte(), expected);
    }
    let mut untimed = Link::default();
    untimed.receive(&frame, 0, &mut |_, _| Ok(())).unwrap();
    assert_eq!([untimed.next_byte(), untimed.next_byte(), untimed.next_byte()], [Some(7), Some(9), Some(6)]);
}

#[test]
fn link_clock_and_control_bytes() {
    let mut link = Link::default();
    assert_eq!(link.sample_sync(1_000), 0.0);
    link.last = Some(24_000);
    link.ap_epoch = 24_000;
    link.mcu_epoch = 180_000_000;
    link.mcu_ticks = 180_000_000 + 72_000;
    // 24,000 AP ticks are 72,000 MCU ticks: one millisecond on both sides.
    assert_eq!(link.sample_sync(48_000), 0.0);
    assert_eq!(link.sample_sync(72_000), 1_000.0);
    assert_eq!(link.sync_peak_us, 1_000.0);
}

#[test]
fn the_power_controller_reads_back_as_one_s50_does() {
    let mut p = sweepersim_chip_allwinner_r16::axp::Axp22x::default();
    let described = &crate::description::s50().circuits;
    let (_, pmic) = described.iter().find(|(_, circuit)| circuit.part == "axp22x").unwrap();
    for (reg, value) in &pmic.options {
        let byte = |text: &str| u8::from_str_radix(&text[2..], 16).unwrap();
        p.start_at(byte(reg), byte(value));
    }
    // Ordered as Linux's 20 PMIC regulators, excluding regulator.0 (dummy).
    // Each tuple is (enabled, selector voltage in mV). The kernel uses
    // input-status bit 0 for RTC and a zero-width selector for DC1SW.
    let on = |reg: u8, bit: u8| p.read(reg) & (1u8 << bit) != 0;
    let mv = |reg, min, step| min + step * u32::from(p.read(reg));
    let rails = [
        (on(0x10, 1), mv(0x21, 1600, 100)),
        (on(0x10, 2), mv(0x22, 600, 20)),
        (on(0x10, 3), mv(0x23, 600, 20)),
        (on(0x10, 4), mv(0x24, 600, 20)),
        (on(0x10, 5), mv(0x25, 1000, 50)),
        (on(0x00, 0), 3000),
        (on(0x10, 6), mv(0x28, 700, 100)),
        (on(0x10, 7), mv(0x29, 700, 100)),
        (on(0x13, 7), mv(0x2a, 700, 100)),
        (on(0x12, 3), mv(0x15, 700, 100)),
        (on(0x12, 4), mv(0x16, 700, 100)),
        (on(0x12, 5), mv(0x17, 700, 100)),
        (on(0x12, 6), mv(0x18, 700, 100)),
        (on(0x12, 0), mv(0x19, 700, 100)),
        (on(0x12, 1), mv(0x1a, 700, 100)),
        (on(0x12, 2), mv(0x1b, 700, 100)),
        (on(0x10, 0), mv(0x1c, 700, 100)),
        (p.read(0x90) & 7 == 3, mv(0x91, 700, 100)),
        (p.read(0x92) & 7 == 3, mv(0x93, 700, 100)),
        (on(0x12, 7), 700),
    ];
    assert_eq!(
        rails.map(|(enabled, _)| enabled),
        [
            true, true, true, true, true, false, true, true, true, true, true, false, false,
            false, false, false, true, false, false, false,
        ]
    );
    assert_eq!(
        rails.map(|(_, voltage)| voltage),
        [
            3300, 1100, 1140, 1100, 1500, 3000, 3300, 2500, 3000, 3300, 3300, 700, 700, 700,
            700, 700, 1100, 3800, 3800, 700,
        ]
    );
}

fn said(report: Option<Report>) -> Option<String> {
    report.map(|report| report_lines::line(&report))
}

fn linux_lines(tap: &mut LinuxTap, clock: Option<(u64, u64)>, now: u64, force: bool) -> Vec<String> {
    tap.batches(clock, now, force).into_iter().map(|rows| report_lines::line(&Report::LinuxEvents(rows))).collect()
}

fn spin(scene: &mut Scene, now: u64, drive: Option<f64>) -> Vec<String> {
    scene.spin(now, drive).iter().map(report_lines::line).collect()
}
