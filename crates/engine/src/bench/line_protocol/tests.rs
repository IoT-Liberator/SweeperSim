// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn service_input_is_an_explicit_separate_bench_command() {
    assert!(parse("service-rx 12AB").is_some());
    for bad in ["service-rx", "service-rx 1", "service-rx XY", "service-rx 00 01"] {
        assert!(parse(bad).is_none());
    }
}

#[test]
fn panel_loader_blink_is_independent_of_the_raw_compare_observer() {
    let mut b = McuHalf::default();
    b.chip.boot(&[], 64);
    b.chip.mcu.rustcpu_init(0x2001_0000, crate::FLASH, crate::FLASH_SIZE, 64 * 1024);
    let m = &b.chip.mcu;
    m.periph_write(0x4002_1018, 4, 9);
    m.periph_write(0x4002_101c, 4, 1);
    m.periph_write(0x4001_0c04, 4, 0x4444_4344);
    m.periph_write(0x4000_002c, 4, 99);
    m.periph_write(0x4000_003c, 4, 75);
    let mut line = String::new();
    for state in [0,1,0] {
        m.periph_write(0x4001_0c0c, 4, state << 10);
        snapshot(&b, true, None, None, &mut line);
        assert!(line.contains(r#""ledPwmPct":75.0"#));
        assert!(line.contains(&format!(r#""panelHighPct":[{}.0,null,null,null]"#, state * 100)));
    }
}

#[test]
fn bin_state_is_explicit_and_persistent() {
    let mut b = McuHalf::default();
    b.chip.boot(&[], 64);
    crate::s50_wiring::switches::restore(&mut b.chip, &b.pinout, &b.robot, &b.world.switches);
    assert!(!b.chip.mcu.gpio_read_input(2, 13));
    for (command, expected) in [("bin out", true), ("bin out", true), ("bin in", false)] {
        let Some(Command::Bin { removed }) = parse(command) else { panic!("bin command") };
        b.set_bin_removed(removed);
        assert_eq!(b.chip.mcu.gpio_read_input(2, 13), expected);
    }
    for bad in ["bin", "bin near", "bin in out"] { assert!(parse(bad).is_none()); }
}

#[test]
fn step_rx_preserves_byte_order_and_enqueue_time() {
    let Some(Command::Step(n, Some(bytes))) = parse("step-rx 36000 00aBff") else {
        panic!("expected step-rx");
    };
    assert_eq!(n, 36000);
    let mut bench = McuHalf::default();
    bench.ticks = 123;
    bench.enqueue(bench.ticks, bytes);
    assert_eq!(bench.next_rx, Some(123));
    assert_eq!(bench.ticks, 123);
    assert_eq!(bench.rx.iter().copied().collect::<Vec<_>>(), [0, 0xab, 0xff]);
    // Legacy rx discards its reply; RX events currently arise only in inject.
    assert!(bench.events.is_empty());
    assert!(parse("step-rx 1 abc").is_none());
    assert!(parse("step-rx 1 zz").is_none());
    assert!(parse("step-rx 1 00 extra").is_none());
    assert!(parse("step-rx 1").is_none());
}

#[test]
fn timed_rx_validates_the_whole_fifo_before_release() {
    for line in [
        "step-rx-timed 10",
        "step-rx-timed 10 0 01 5",
        "step-rx-timed 10 0 01 5 abc",
        "step-rx-timed 10 0 01 5 zz",
        "step-rx-timed 10 0 01 5 +a",
        "step-rx-timed 10 5 01 5 02 4 03",
        "step-rx-timed 10 5 01 5 02 11 03",
        "step-rx-timed 10 0 01 18446744073709551615 02",
        "step-rx-timed 18446744073709551615 0 01",
    ] {
        assert!(parse(line).is_none(), "{line}");
    }
}

#[test]
fn timed_rx_releases_at_mapped_ap_ticks_in_fifo_order() {
    let Some(Command::TimedStep(step)) =
        parse("step-rx-timed 48000 12000 00ab 12000 ff 36000 12 48000 34")
    else {
        panic!("expected timed step");
    };
    assert_eq!(step.ticks, 144000);
    assert_eq!(step.groups.len(), 3);
    let mut bench = McuHalf::default();
    bench.ticks = 123;
    let end = bench.ticks + step.ticks;
    let mut boundaries = Vec::new();
    // Observe the real enqueue path without running firmware. Leave RX
    // undrained so later releases must retain the first serial deadline.
    step.run(&mut bench, end, |bench, until| {
        boundaries.push((bench.ticks, until, bench.next_rx, bench.rx.len()));
        bench.ticks = until;
        Ok(())
    })
    .unwrap();
    assert_eq!(
        boundaries,
        [
            (123, 36123, None, 0),
            (36123, 108123, Some(36123), 3),
            (108123, 144123, Some(36123), 4),
        ]
    );
    assert_eq!(bench.ticks, end);
    assert_eq!(bench.next_rx, Some(36123));
    assert_eq!(
        bench.rx.iter().copied().collect::<Vec<_>>(),
        [0, 0xab, 0xff, 0x12, 0x34]
    );
}

#[test]
fn timed_rx_preserves_prior_backlog_and_scheduled_spacing() {
    let Some(Command::TimedStep(step)) =
        parse("step-rx-timed 20 0 a0 0 a1a2 10 b0 10 b1 20 c0")
    else {
        panic!("expected timed step");
    };
    let mut bench = McuHalf::default();
    bench.ticks = 100;
    bench.enqueue(100, vec![0x01, 0x02]);
    // A prior serial transfer has already reserved the next RX slot.
    bench.next_rx = Some(500);
    let end = bench.ticks + step.ticks;
    step.run(&mut bench, end, |bench, until| {
        assert_eq!(bench.next_rx, Some(500));
        assert_eq!(bench.rx.len(), if until == 130 { 5 } else { 7 });
        bench.ticks = until;
        Ok(())
    })
    .unwrap();
    assert_eq!(bench.ticks, 160);
    assert_eq!(bench.next_rx, Some(500));
    assert_eq!(
        bench.rx.iter().copied().collect::<Vec<_>>(),
        [0x01, 0x02, 0xa0, 0xa1, 0xa2, 0xb0, 0xb1, 0xc0]
    );
}

#[test]
fn a_scene_command_carries_its_geometry_words() {
    let Some(Command::Lidar(w, h, cell, at, grid, edge, ground)) = parse("lidar 2 1 0.5 0.25 0.25 1.5 .. 0 1 2 1 mesh=/a%20b/c.mesh")
    else {
        panic!("expected lidar");
    };
    assert_eq!((w, h, cell, at, grid.as_str(), edge), (2, 1, 0.5, [0.25, 0.25, 1.5], "..", Some([0.0, 1.0, 2.0, 1.0])));
    assert_eq!(ground.mesh.unwrap(), std::path::Path::new("/a b/c.mesh"));
    let Some(Command::Lidar(.., ground)) = parse("lidar 1 1 1 0 0 0 .") else { panic!("expected lidar") };
    assert!(ground.is_empty());
    let Some(Command::Bad(reason)) = parse("lidar 1 1 1 0 0 0 . mesh=a mesh=b") else { panic!("expected a refusal") };
    assert!(reason.contains("twice"), "{reason}");
    // Words with = in other commands are not geometry.
    assert!(parse("drive 0.1 mesh=a").is_none());
}
