// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn explicitly_supplied_image_keeps_its_bytes_and_length_checks() {
    let root = std::env::temp_dir().join(format!("sweepersim-custom-kernel-{}", std::process::id()));
    std::fs::create_dir_all(&root).unwrap();
    let file = root.join("custom");
    let config = Config {
        robot: crate::robot::s50().clone(),
        registers: Default::default(),
        boot: BootSource::Directory(root.clone()), kernel: Some(file.clone()), firmware: PathBuf::new(), scene: String::new(),
        magnetic_field_ut: None, unicorn_lib: PathBuf::new(), shim_dir: PathBuf::new(),
        worker: None, seconds: None, auto_clean: false, realtime: false, parallel: true,
        trace: false, trace_duty: false, ap_speed: ApSpeed::default(), map_saving: false,
    };
    let synthetic = b"synthetic custom input";
    std::fs::write(&file, synthetic).unwrap();
    assert_eq!(kernel(&config).unwrap(), synthetic);
    std::fs::write(&file, &synthetic[..3]).unwrap();
    assert!(kernel(&config).unwrap_err().contains("length"));
    std::fs::remove_dir_all(&root).unwrap();
}

/// A minimal version 17 blob: one root node with the given properties.
fn tree(properties: &[(&str, &[u8])]) -> Vec<u8> {
    let mut strings = Vec::new();
    let mut body = vec![0, 0, 0, 1, 0, 0, 0, 0];
    for (name, value) in properties {
        body.extend(3u32.to_be_bytes());
        body.extend((value.len() as u32).to_be_bytes());
        body.extend((strings.len() as u32).to_be_bytes());
        body.extend(*value);
        body.resize((body.len() + 3) & !3, 0);
        strings.extend(name.as_bytes());
        strings.push(0);
    }
    body.extend([0, 0, 0, 2, 0, 0, 0, 9]);
    let mut blob = DTB_MAGIC.to_vec();
    for word in [40 + body.len() + strings.len(), 40, 40 + body.len(), 40, 17, 16, 0, strings.len(), body.len()] {
        blob.extend((word as u32).to_be_bytes());
    }
    blob.extend(body);
    blob.extend(strings);
    blob
}

#[test]
fn a_device_tree_gets_the_initramfs_range_and_nothing_else_changes() {
    let empty: [(&str, &[u8]); 3] =
        [("model", b"x\0"), ("linux,initrd-start", &[0; 4]), ("linux,initrd-end", &[0; 8])];
    let mut blob = tree(&empty);
    set_initrd_range(&mut blob, 0x4800_0000, 0x1234).unwrap();
    let filled: [(&str, &[u8]); 3] = [
        ("model", b"x\0"),
        ("linux,initrd-start", &0x4800_0000u32.to_be_bytes()),
        ("linux,initrd-end", &0x4800_1234u64.to_be_bytes()),
    ];
    assert_eq!(blob, tree(&filled));
    let mut missing = tree(&[("linux,initrd-start", &[0; 4])]);
    assert!(set_initrd_range(&mut missing, 0x4800_0000, 1).unwrap_err().contains("initrd-end"));
    assert!(set_initrd_range(&mut blob[..50], 0x4800_0000, 1).is_err());
}

#[test]
fn diagnostic_copy_in_the_stock_slot_is_refused() {
    let root = std::env::temp_dir().join(format!("sweepersim-synthetic-kernel-{}", std::process::id()));
    std::fs::create_dir_all(&root).unwrap();
    let config = Config {
        robot: crate::robot::s50().clone(),
        registers: Default::default(),
        boot: BootSource::Directory(root.clone()), kernel: None, firmware: PathBuf::new(), scene: String::new(), magnetic_field_ut: None,
        unicorn_lib: PathBuf::new(), shim_dir: PathBuf::new(), worker: None, seconds: None,
        auto_clean: false, realtime: false, parallel: true, trace: false, trace_duty: false,
        ap_speed: ApSpeed::default(),
        map_saving: false,
    };
    let at = 0xc076_c614usize - 0xc000_8000;
    let mut diagnostic = vec![0x5a; at + 16];
    diagnostic[at..at + 4].copy_from_slice(&0xe3e0_0012u32.to_le_bytes());
    diagnostic[at + 4..at + 8].copy_from_slice(&0xe12f_ff1eu32.to_le_bytes());
    std::fs::write(root.join("Image"), &diagnostic).unwrap();
    let refused = kernel(&config).err().unwrap();
    let mut original = diagnostic.clone();
    original[at..at + 8].fill(0xa5);
    std::fs::write(root.join("Image"), &original).unwrap();
    let loaded = kernel(&config).unwrap();
    std::fs::remove_dir_all(&root).unwrap();
    assert!(refused.contains("diagnostic stub"));
    assert_eq!(loaded, original);
    assert_ne!(image_sha256(&loaded), image_sha256(&diagnostic));
    assert!(check_stock_image(&loaded[..at]).unwrap_err().contains("too short"));
}

#[test]
fn sha256_matches_the_published_vectors() {
    // FIPS 180-2, appendix B, and the digest of nothing.
    for (data, digest) in [
        (vec![], "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"),
        (b"abc".to_vec(), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"),
        (
            b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq".to_vec(),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1",
        ),
        (vec![b'a'; 1_000_000], "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0"),
    ] {
        assert_eq!(image_sha256(&data), digest, "{} bytes", data.len());
    }
}

#[test]
fn banner_digest_is_sha256_of_the_complete_buffer() {
    let expected = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad";
    let field = compass::WorldField::resolve("lidar 1 1 1 0 0 0 . magneticFieldUt=1,2,-3", None).unwrap();
    for (custom, source) in [(false, "default"), (true, "option")] {
        let mut out = String::new();
        let mut listen = |_, report: Report| {
            out += &apps_text::line(&report);
            out.push('\n');
            Ok(())
        };
        input_banner(&mut listen, &image_sha256(b"abc"), custom, &BootSource::Directory("boot".into()), field).unwrap();
        assert_eq!(out, format!(
            "Raw Image sha256={expected} source={source} · FEX · ATAGS · initramfs\nMAGNETIC_FIELD_UT 1,2,-3 source=scene\n"
        ));
    }
}

#[test]
fn the_board_refuses_a_scanner_that_is_not_360_bins() {
    let sensor = |bins| crate::sensors::lidar::Sensor { bins, ..crate::sensors::lidar::Sensor::REFERENCE };
    assert_eq!(check_scanner(&sensor(360), "m"), Ok(()));
    assert_eq!(
        check_scanner(&sensor(400), "switchbot_k10_plus").unwrap_err(),
        "the R16 board's LDS wire format addresses 360 samples per turn; model switchbot_k10_plus has 400"
    );
}

fn member(name: &[u8], data: &[u8]) -> Vec<u8> {
    let mut header = b"070701".to_vec();
    for field in 0..13 {
        let value = match field {
            6 => data.len(),
            11 => name.len() + 1,
            _ => 0,
        };
        header.extend_from_slice(format!("{value:08x}").as_bytes());
    }
    header.extend_from_slice(name);
    header.push(0);
    header.resize((header.len() + 3) & !3, 0);
    header.extend_from_slice(data);
    header.resize((header.len() + 3) & !3, 0);
    header
}

#[test]
fn init_is_replaced_in_place_and_other_members_keep_their_bytes() {
    let before = member(b"bin/tool", b"12345");
    let after = [member(b"etc/x", b"y"), member(b"TRAILER!!!", b"")].concat();
    let archive = [before.clone(), member(b"init", b"old script"), after.clone()].concat();
    let result = initramfs(&archive, b"#!/bin/sh\nnew\n").unwrap();
    let expected = [before, member(b"init", b"#!/bin/sh\nnew\n"), after].concat();
    assert_eq!(result, expected);
    assert_eq!(initramfs(&result, b"x").unwrap().len() % 4, 0);
    assert!(initramfs(&[member(b"a", b"b"), member(b"TRAILER!!!", b"")].concat(), b"x").is_err());
    assert!(initramfs(&archive, b"").is_err());
    assert!(initramfs(b"070701", b"x").is_err());
}

fn ray(bin: u64, distance: f64) -> RaySample {
    RaySample { tick: bin, bin, origin: [0.0; 2], end: [0.0; 2], distance, blocked: false }
}

#[test]
fn cap_holes_keep_lds_slots_checksums_and_observer_ticks() {
    let robot = crate::robot::resolve_value("roborock_s50").unwrap().robot;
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
    let observer = apps_text::line(&Report::Scan(scene.take_scan()));
    assert_eq!(observer.matches(",0]").count(), 21);
}

#[test]
fn lds_frame_matches_the_reference_encoder() {
    // Expected bytes were produced by the reference host's encoder.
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
    let text = apps_text::line(&Report::Scan(scene.take_scan()));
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
    let frame = |ticks: u64, events: &[[u64; 4]]| Frame {
        ticks,
        events: events.to_vec(),
        ..Frame::default()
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
fn kernel_lines_are_found_in_ram_once_and_format_strings_left_out() {
    let klog = KlogGrep { pattern: b"BogoMIPS".to_vec(), at: 0 };
    let mut ram = vec![0u8; 256];
    let text = b"<6>Calibrating delay loop... 48.00 BogoMIPS (lpj=240000)\n<6>other\nCalibrating... %lu.%02lu BogoMIPS (lpj=%lu)\n<6>Calibrating delay loop... 48.00 BogoMIPS (lpj=240000)\n";
    ram[10..10 + text.len()].copy_from_slice(text);
    assert_eq!(klog.lines(&ram), ["<6>Calibrating delay loop... 48.00 BogoMIPS (lpj=240000)"]);
}

#[test]
fn map_saving_is_seeded_right_after_the_data_partition_is_made() {
    let script = "#!/bin/sh\nmount -t tmpfs tmpfs /run\nmount -t tmpfs tmpfs /mnt/data\nstart-services\n";
    let seeded = String::from_utf8(seed_map_saving(script.as_bytes()).unwrap()).unwrap();
    assert_eq!(
        seeded,
        "#!/bin/sh\nmount -t tmpfs tmpfs /run\nmount -t tmpfs tmpfs /mnt/data\n\
         mkdir -p /mnt/data/rockrobo\nprintf '1\\n' >/mnt/data/rockrobo/lab.cfg\nstart-services\n"
    );
    assert!(seed_map_saving(b"#!/bin/sh\nexit 0\n").unwrap_err().contains("app/start"));
}

#[test]
fn ap_speed_is_exact_in_thousandths() {
    assert_eq!(ApSpeed::default().slice_bytes(), 1_600_000);
    assert_eq!(ApSpeed::default().to_string(), "4");
    assert!(ApSpeed::default().is_default());
    assert!(!ApSpeed::parse("1").unwrap().is_default());
    assert_eq!(ApSpeed::parse("1").unwrap().slice_bytes(), 400_000);
    for (text, bytes, shown) in [("1", 400_000, "1"), ("4", 1_600_000, "4"), ("1.5", 600_000, "1.5"), ("0.25", 100_000, "0.25"), ("2.125", 850_000, "2.125"), ("64", 25_600_000, "64")] {
        let speed = ApSpeed::parse(text).unwrap();
        assert_eq!((speed.slice_bytes(), speed.to_string().as_str()), (bytes, shown), "{text}");
    }
    assert!(ApSpeed::parse("4").unwrap().is_default());
    assert!(ApSpeed::parse("4.000").unwrap().is_default());
    for bad in ["0", "0.000", "64.001", "1.0005", "-1", "1e3", "", ".5", "5.", "x", "4x"] {
        assert!(ApSpeed::parse(bad).is_err(), "{bad}");
    }
}

#[test]
fn processor_uart_serializes_tx_writes_and_keeps_later_idle_gaps() {
    let mut link = Link { wire: Some(0), ..Link::default() };
    let frame = Frame { events: vec![[100, 2, 7, 0], [228, 2, 9, 0], [2500, 2, 6, 0]], ..Frame::default() };
    link.receive(&frame, 0, &mut |_, _| Ok(())).unwrap();
    for (now, expected) in [(724, None), (725, Some(7)), (1349, None), (1350, Some(9)),
                            (3124, None), (3125, Some(6))] {
        link.mcu_ticks = now;
        assert_eq!(link.next_byte(), expected);
    }
    let mut legacy = Link::default();
    legacy.receive(&frame, 0, &mut |_, _| Ok(())).unwrap();
    assert_eq!([legacy.next_byte(), legacy.next_byte(), legacy.next_byte()], [Some(7), Some(9), Some(6)]);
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
    assert_eq!(hex_bytes(&["0a", "FF10"]), Some(vec![0x0a, 0xff, 0x10]));
    assert_eq!(hex_bytes(&["0"]), None);
    assert_eq!(hex_bytes(&["zz"]), None);
    assert_eq!(hex_bytes(&[]), None);
}

#[test]
fn base64_is_the_standard_alphabet_with_padding() {
    let cases = [("", ""), ("f", "Zg=="), ("fo", "Zm8="), ("foo", "Zm9v"), ("foobar", "Zm9vYmFy")];
    for (plain, coded) in cases {
        assert_eq!(base64(plain.as_bytes()), coded);
    }
    assert_eq!(base64(&[0xfb, 0xff, 0xbf]), "+/+/");
}

/// A grid with 70 free cells on row 600 from column 500, a wall at (510,
/// 601) and a cell of another value at (569, 601).
fn small_grid() -> Vec<u8> {
    let mut grid = vec![0u8; GRID * GRID];
    grid[600 * GRID + 500..600 * GRID + 570].fill(255);
    grid[601 * GRID + 510] = 1;
    grid[601 * GRID + 569] = 7;
    grid
}

#[test]
fn grid_is_cropped_to_its_known_cells_and_run_length_coded() {
    assert_eq!(encode_grid(&vec![0; GRID * GRID]), None);
    // Free 64 + 6; then, on the next row, unknown 10, wall 1, unknown 58,
    // other 1: BF 85 09 40 39 C0.
    assert_eq!(
        encode_grid(&small_grid()).unwrap(),
        "x=500 y=600 w=70 h=2 cell_mm=50 size=1024 walls=1 free=70 rle=v4UJQDnA"
    );
}

fn info(valid: u8, x: i16, y: i16, yaw: f32, path: &[(i16, i16)]) -> Vec<u8> {
    let mut info = vec![0u8; INFO_PATH + 4 * 8];
    info[0] = valid;
    info[4..6].copy_from_slice(&x.to_le_bytes());
    info[6..8].copy_from_slice(&y.to_le_bytes());
    info[8..12].copy_from_slice(&yaw.to_le_bytes());
    info[0x18..0x1c].copy_from_slice(&(path.len() as u32).to_le_bytes());
    for (i, (px, py)) in path.iter().enumerate() {
        info[INFO_PATH + 4 * i..INFO_PATH + 4 * i + 2].copy_from_slice(&px.to_le_bytes());
        info[INFO_PATH + 4 * i + 2..INFO_PATH + 4 * i + 4].copy_from_slice(&py.to_le_bytes());
    }
    info
}

/// A grid with two 3 x 2 floors and a `SharedMapInfo` that divides them.
fn two_rooms() -> (Vec<u8>, Vec<u8>) {
    let mut grid = vec![0u8; GRID * GRID];
    let mut info = vec![0u8; ROOMS_PLANE + GRID * GRID];
    for y in 600..602 {
        for x in 500..506 {
            grid[y * GRID + x] = 255;
            // The upper bits of the plane are not room numbers.
            info[ROOMS_PLANE + y * GRID + x] = 0x60 | if x < 503 { 1 } else { 2 };
        }
        grid[y * GRID + 506] = 1;
        info[ROOMS_PLANE + y * GRID + 506] = 2;
    }
    info[ROOMS_PLANE + 700 * GRID + 700] = 3;
    (grid, info)
}

#[test]
fn robot_map_rooms_are_sent_only_while_valid_and_only_on_the_floor() {
    let (grid, mut info) = two_rooms();
    let mut map = RobotMap::new(2.0, 0);
    let plain = map.lines(2.0, Ok((grid.clone(), info.clone())));
    assert!(!plain.iter().any(|line| line.starts_with("ROBOT_MAP_ROOMS")), "{plain:?}");
    info[ROOMS_VALID] = 1;
    // Two runs of three per row: (1, 3) (2, 3) twice.
    let words = format!("x=500 y=600 w=6 h=2 cell_mm=50 size=1024 rooms=2 cells=12 rle={}", base64(&[1, 2, 2, 2, 1, 2, 2, 2]));
    assert_eq!(map.lines(4.0, Ok((grid.clone(), info.clone())))[0], format!("ROBOT_MAP_ROOMS t=4.000 {words}"));
    let again = map.lines(6.0, Ok((grid.clone(), info.clone())));
    assert!(again.iter().all(|line| line.starts_with("ROBOT_MAP_POSE")), "{again:?}");
    info[ROOMS_VALID] = 0;
    assert_eq!(map.lines(8.0, Ok((grid.clone(), info.clone())))[0], "ROBOT_MAP_ROOMS t=8.000 rooms=0");
    assert_eq!(map.lines(10.0, Ok((grid.clone(), info.clone()))).len(), 1);
    // A short file has no plane at all.
    info.truncate(INFO_PATH + 8);
    assert_eq!(map.lines(12.0, Ok((grid, info))).len(), 1);
}

#[test]
fn robot_map_lines_say_changes_once_and_send_only_new_path_points() {
    let mut map = RobotMap::new(2.0, 0);
    assert_eq!((map.every, map.next), (48_000_000, 48_000_000));
    assert_eq!(RobotMap::new(2.0, 50_000_000).next, 96_000_000);
    assert_eq!(map.lines(2.0, Err(("GridMap", "absent"))), ["ROBOT_MAP_STATUS t=2.000 state=none file=GridMap"]);
    assert!(map.lines(4.0, Err(("GridMap", "absent"))).is_empty());
    let empty = vec![0u8; GRID * GRID];
    assert_eq!(
        map.lines(6.0, Ok((empty.clone(), info(0, 0, 0, 0.0, &[])))),
        [
            "ROBOT_MAP_STATUS t=6.000 state=empty",
            "ROBOT_MAP_POSE t=6.000 valid=0 x_mm=0 y_mm=0 yaw=0.0000 path=0",
        ]
    );
    let two = info(1, -982, -2200, 0.5, &[(10, 20), (30, -40)]);
    assert_eq!(
        map.lines(8.0, Ok((small_grid(), two.clone()))),
        [
            "ROBOT_MAP_STATUS t=8.000 state=ok",
            "ROBOT_MAP_GRID t=8.000 x=500 y=600 w=70 h=2 cell_mm=50 size=1024 walls=1 free=70 rle=v4UJQDnA",
            "ROBOT_MAP_POSE t=8.000 valid=1 x_mm=-982 y_mm=-2200 yaw=0.5000 path=2",
            "ROBOT_MAP_PATH t=8.000 from=0 to=2 pts=10,20;30,-40",
        ]
    );
    // Nothing changed but the time: the pose alone.
    assert_eq!(
        map.lines(10.0, Ok((small_grid(), two))),
        ["ROBOT_MAP_POSE t=10.000 valid=1 x_mm=-982 y_mm=-2200 yaw=0.5000 path=2"]
    );
    let three = info(1, -982, -2200, 0.5, &[(10, 20), (30, -40), (50, 60)]);
    assert_eq!(
        map.lines(12.0, Ok((small_grid(), three)))[1..],
        ["ROBOT_MAP_PATH t=12.000 from=2 to=3 pts=50,60"]
    );
    // A shorter or rewritten path replaces the old one.
    let other = info(1, 5, 6, -1.25, &[(7, 8)]);
    assert_eq!(map.lines(14.0, Ok((small_grid(), other)))[1..], ["ROBOT_MAP_PATH t=14.000 from=0 to=1 pts=7,8"]);
    // A failed read is said once and leaves the memory alone.
    assert_eq!(
        map.lines(16.0, Err(("SharedMapInfo", "busy"))),
        ["ROBOT_MAP_STATUS t=16.000 state=unreadable file=SharedMapInfo reason=busy"]
    );
    assert_eq!(
        map.lines(18.0, Ok((small_grid(), info(1, 5, 6, -1.25, &[(7, 8)])))),
        [
            "ROBOT_MAP_STATUS t=18.000 state=ok",
            "ROBOT_MAP_POSE t=18.000 valid=1 x_mm=5 y_mm=6 yaw=-1.2500 path=1",
        ]
    );
    assert_eq!(
        map.lines(20.0, Ok((vec![0; 10], Vec::new()))),
        ["ROBOT_MAP_STATUS t=20.000 state=unreadable file=GridMap reason=size"]
    );
    // After the file is gone, everything is sent again.
    map.lines(22.0, Err(("GridMap", "absent")));
    assert_eq!(map.lines(24.0, Ok((small_grid(), info(1, 5, 6, -1.25, &[(7, 8)])))).len(), 4);
    // A path count beyond the file is cut to what the file holds.
    let mut long = info(1, 0, 0, 0.0, &[]);
    long[0x18..0x1c].copy_from_slice(&1000u32.to_le_bytes());
    assert!(map.lines(26.0, Ok((empty, long)))[1].ends_with(" path=8"));
    assert_eq!(robot_map_period("0.09"), Err("robot-map SECONDS (0.1 to 3600) or off".into()));
}

#[test]
fn the_power_controller_reads_back_as_one_s50_does() {
    let mut p = sweepersim_chip_allwinner_r16::axp::Axp22x::default();
    for (reg, value) in power_controller().options {
        let byte = |text: &str| u8::from_str_radix(&text[2..], 16).unwrap();
        p.start_at(byte(&reg), byte(&value));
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
    report.map(|report| apps_text::line(&report))
}

fn linux_lines(tap: &mut LinuxTap, clock: Option<(u64, u64)>, now: u64, force: bool) -> Vec<String> {
    tap.batches(clock, now, force).into_iter().map(|rows| apps_text::line(&Report::LinuxEvents(rows))).collect()
}

fn spin(scene: &mut Scene, now: u64, drive: Option<f64>) -> Vec<String> {
    scene.spin(now, drive).iter().map(apps_text::line).collect()
}
