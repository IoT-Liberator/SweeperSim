// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::sync::Mutex;

#[path = "../../../tests/common/echo.rs"]
mod echo;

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

/// What goes onto the link, `[tick, byte]`, in each reply to `lines` of a chip
/// whose far end the lines are.
fn received(lines: &[&str]) -> Vec<Vec<[u64; 2]>> {
    #[derive(Clone, Default)]
    struct Replies(Arc<Mutex<Vec<u8>>>);
    impl Write for Replies {
        fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().write(bytes)
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    let replies = Replies::default();
    let image = std::env::temp_dir().join(format!("sweepersim-lines-{}-{:?}.bin", std::process::id(), std::thread::current().id()));
    std::fs::write(&image, echo::echo()).unwrap();
    let chip = Chip { image: image.clone(), ram_kib: 64, external: true, trace: false };
    let lines = lines.iter().map(|line| Ok(line.to_string())).collect::<Vec<_>>().into_iter();
    run(chip, crate::robot::s50().clone(), lines, replies.clone()).unwrap();
    std::fs::remove_file(image).unwrap();
    let text = String::from_utf8(replies.0.lock().unwrap().clone()).unwrap();
    text.lines()
        .map(|reply| {
            let reply: serde_json::Value = serde_json::from_str(reply).unwrap();
            assert_eq!(reply["error"], serde_json::Value::Null);
            reply["events"]
                .as_array()
                .unwrap()
                .iter()
                .filter(|event| event[1] == 3)
                .map(|event| [event[0].as_u64().unwrap(), event[2].as_u64().unwrap()])
                .collect()
        })
        .collect()
}

#[test]
fn timed_rx_releases_at_mapped_ap_ticks_in_fifo_order() {
    let replies = received(&[
        "step 100",
        "step-rx-timed 48000 12000 00ab 12000 ff 36000 12 48000 34",
        "step 1000",
    ]);
    let spaced = |at: u64, n: u64| [100 + at + n * crate::CHAR_TICKS, [0, 0xab, 0xff][n as usize]];
    assert_eq!(replies[0], [] as [[u64; 2]; 0]);
    assert_eq!(replies[1], [spaced(36000, 0), spaced(36000, 1), spaced(36000, 2), [108100, 0x12]]);
    // Released at the step's last tick: it goes out in the next one.
    assert_eq!(replies[2], [[144100, 0x34]]);
}

#[test]
fn timed_rx_keeps_the_spacing_of_what_is_already_queued() {
    let replies = received(&["step-rx 100 0102", "step-rx-timed 1000 0 a0 0 a1"]);
    let gap = crate::CHAR_TICKS;
    assert_eq!(replies[0], [[0, 1]]);
    assert_eq!(replies[1], [[gap, 2], [2 * gap, 0xa0], [3 * gap, 0xa1]]);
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
    let Some(Command::Refused(reason)) = parse("lidar 1 1 1 0 0 0 . mesh=a mesh=b") else { panic!("expected a refusal") };
    assert!(reason.contains("twice"), "{reason}");
    // Words with = in other commands are not geometry.
    assert!(parse("drive 0.1 mesh=a").is_none());
}
