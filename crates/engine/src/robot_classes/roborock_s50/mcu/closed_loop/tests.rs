// SPDX-License-Identifier: Apache-2.0
use super::*;
mod currents;
mod dock_station;
mod duty_trace;
mod inputs;
use crate::world::ACTUATION_LEAD;
use duty_trace::DutyTrace;

/// Bridges on, both wheels forward at `duty` of TIM3's period.
fn power(mcu: &cortexsim_core::Mcu, duty: f64) {
    mcu.periph_write(
        0x4002_1018,
        4,
        mcu.periph_read(0x4002_1018, 4) | (1 << 2) | (1 << 6),
    );
    mcu.periph_write(0x4002_101c, 4, mcu.periph_read(0x4002_101c, 4) | (1 << 1));
    mcu.periph_write(0x4001_080c, 4, 1 << 11);
    mcu.periph_write(0x4000_042c, 4, 999);
    mcu.periph_write(0x4000_0420, 4, (1 << 12) | (1 << 8));
    mcu.periph_write(0x4000_0440, 4, (duty * 1000.0) as u32);
    mcu.periph_write(0x4000_043c, 4, (duty * 1000.0) as u32);
    mcu.periph_write(0x4001_180c, 4, 0x80);
    mcu.periph_write(0x4000_0400, 4, 1);
}

/// A bench driving at a wall 0.25 m ahead, without firmware.
fn bench() -> McuHalf {
    let mut bench = McuHalf::default();
    bench.chip.boot(&[], 64);
    bench.drive(0.0, 0.0);
    let grid: String = (0..40)
        .flat_map(|j| (0..40).map(move |i| (i, j)))
        .map(|(i, j)| {
            if i == 0 || j == 0 || i == 39 || j == 39 {
                '#'
            } else {
                '.'
            }
        })
        .collect();
    bench
        .attach_scene(
            (40, 40, 0.05),
            &grid,
            [1.95 - 0.1765 - 0.25, 1.0, 0.0],
            None,
            &Default::default(),
        )
        .unwrap();
    power(&bench.chip.mcu, 0.6);
    assert!(
        crate::robot_classes::roborock_s50::wiring::motors::read_drive(&bench.chip, &bench.pinout)
            == [0.6; 2]
    );
    bench
}

/// A [`bench`] whose duty trace goes to the sink.
fn traced_bench() -> (McuHalf, Sink) {
    let mut bench = bench();
    let sink = Sink::default();
    bench.world.body.as_mut().unwrap().watch = Some(Box::new(DutyTrace::new(sink.clone())));
    (bench, sink)
}

/// Run the bench to `end` as advance_batch does, minus the CPU: act at
/// every deadline.
fn run(bench: &mut McuHalf, end: u64) {
    while bench.ticks < end {
        bench.advance_motion(true);
        let deadline = bench.deadline(end);
        assert!(deadline > bench.ticks);
        bench.ticks = deadline;
    }
}

#[test]
fn robot_live_tracks_bridge_commands_delivered_edges_and_pressed_bumper() {
    let mut bench = bench();
    run(&mut bench, 80 * physics::SPAN);
    // A change exactly at the boundary distinguishes the electrical
    // command from the preceding span's mean used to drive the solver.
    bench.chip.mcu.periph_write(0x4000_0440, 4, 125);
    bench.advance_motion(true);
    let row = bench.take_robot_live().unwrap();
    assert!(bench.take_robot_live().is_none());
    assert_eq!(row.ticks, bench.ticks);
    assert_eq!(row.duty, [0.125, 0.6]);
    assert_eq!(
        row.duty,
        crate::robot_classes::roborock_s50::wiring::motors::read_drive(&bench.chip, &bench.pinout)
    );
    assert_eq!(bench.world.body.as_ref().unwrap().duty, [0.6; 2]);
    assert!(row.rim.iter().all(|v| *v > 0.0) && row.velocity[0] > 0.0);
    assert_eq!(row.bumper, 0);
    assert_eq!(row.flags & latest_io::IMU_VALID, 0);
    for (i, count) in row.pulses.into_iter().enumerate() {
        let rises = bench
            .events
            .iter()
            .filter(|e| e[1] == 6 + i as u64 && e[2] == 1)
            .count();
        assert!(rises > 0);
        assert_eq!(count, rises as u64);
    }
    bench.chip.mcu.periph_write(0x4000_0440, 4, 600);
    run(&mut bench, 800 * physics::SPAN);
    bench.advance_motion(true);
    let row = bench.take_robot_live().unwrap();
    assert_eq!(row.bumper, 0b11);
    for (i, pin) in [8, 10].into_iter().enumerate() {
        assert_eq!(
            row.bumper & (1 << i) != 0,
            bench.chip.mcu.gpio_read_input(3, pin)
        );
    }
    let physics::Reply::Snapshot(s) = bench
        .world
        .physics
        .as_ref()
        .unwrap()
        .send(physics::Request::Snapshot)
    else {
        panic!()
    };
    assert!(row.travel_mm >= 4.5);
    assert!((row.travel_mm - s.compression[0].max(s.compression[1])).abs() < 1e-9);
}

/// The IMU of the description beside the bench's chip, as `start_mcu` puts it.
fn fit_imu(bench: &mut McuHalf) {
    let circuit = bench
        .pinout
        .circuits
        .iter()
        .find(|c| c.part == "bmi160")
        .unwrap()
        .clone();
    bench.chip.attach(&circuit).unwrap();
    bench.points = crate::robot_classes::roborock_s50::wiring::circuits::Points::of(
        &bench.chip,
        &bench.pinout.circuits,
    );
}

#[test]
fn robot_live_turn_matches_drdy_and_all_six_spi2_registers() {
    let mut bench = bench();
    // Opposed bridges, left reverse and right forward: positive yaw.
    bench.chip.mcu.periph_write(0x4001_180c, 4, 0);
    fit_imu(&mut bench);
    // A fresh device is suspended. Exercise the same SPI interface as
    // the MCU, configuring two normal, co-timed streams on INT1.
    let mcu = &bench.chip.mcu;
    mcu.periph_write(0x4001_0c04, 4, 0x4443_4444);
    mcu.periph_write(0x4001_0c10, 4, 1 << 12);
    mcu.periph_write(0x4000_3800, 2, 0x0344);
    for (reg, value) in [
        (0x51, 0x10),
        (0x53, 0x0a),
        (0x56, 0x80),
        (0x7e, 0x11),
        (0x7e, 0x15),
    ] {
        mcu.periph_write(0x4001_0c14, 4, 1 << 12);
        mcu.periph_write(0x4000_380c, 2, reg);
        mcu.periph_write(0x4000_380c, 2, value);
        mcu.periph_write(0x4001_0c10, 4, 1 << 12);
    }
    mcu.step_batch((56 * PER_MS) as u32);
    // No slice ran, so the part is told here that its bus was talked to.
    let since = mcu.sys().effective_instruction_count();
    let name = bench
        .pinout
        .circuits
        .iter()
        .find(|c| c.part == "bmi160")
        .unwrap()
        .name
        .clone();
    bench.chip.with_imu(&name, |imu| imu.transaction(0, since));
    let run_ticks = 160 * physics::SPAN;
    let opts = crate::Options {
        external: true,
        image: Default::default(),
        ram_kib: 64,
    };
    // Exercise the real latch and DRDY scheduler without running a CPU.
    while bench.ticks < run_ticks {
        bench.inject(&opts).unwrap();
        bench.ticks = bench.deadline(run_ticks);
        bench.chip.skip_to(bench.ticks);
    }
    bench.advance_motion(true);
    let row = bench.take_robot_live().unwrap();
    assert_ne!(row.flags & latest_io::IMU_VALID, 0);
    let rises: Vec<_> = bench
        .events
        .iter()
        .filter(|e| e[1] == 5 && e[2] == 1)
        .map(|e| e[0])
        .collect();
    // One a period from the configuration on, short of the run's last tick.
    assert_eq!(rises.len(), 39);
    assert_eq!(row.imu_hz, 100);
    assert!(rises
        .windows(2)
        .all(|p| (p[1] - p[0]) * u64::from(row.imu_hz) == 1000 * PER_MS));
    assert_eq!(row.duty, [-0.6, 0.6]);
    assert!(row.rim[0] < 0.0 && row.rim[1] > 0.0 && row.velocity[1] > 0.0);
    assert!(row.raw_gyro[2] > 0);
    // The test alone selects the BMI160 on PB12 and clocks out 0x0c..17.
    let mcu = &bench.chip.mcu;
    mcu.periph_write(0x4001_0c04, 4, 0x4443_4444);
    mcu.periph_write(0x4001_0c10, 4, 1 << 12);
    mcu.periph_write(0x4000_3800, 2, 0x0344);
    mcu.periph_write(0x4001_0c14, 4, 1 << 12);
    let exchange = |byte| {
        mcu.periph_write(0x4000_380c, 2, byte);
        mcu.periph_read(0x4000_380c, 2) as u8
    };
    exchange(0x8c);
    for word in row.raw_gyro.into_iter().chain(row.raw_accel) {
        assert_eq!(word, i16::from_le_bytes([exchange(0), exchange(0)]));
    }
}

/// The duties the spans of a free robot were integrated with, in order,
/// when the left wheel's compare register is `pulse` for `length` ticks
/// from `at` (full duty on the left only) and zero before and after.
/// The loop stops at every edge and at most 128 ticks apart, as the
/// board's does.
fn applied(at: u64, length: u64, spans: u64) -> Vec<[f64; 2]> {
    const CCR4: u32 = 0x4000_0440;
    let mut bench = McuHalf::default();
    bench.chip.boot(&[], 64);
    bench.drive(0.0, 0.0);
    power(&bench.chip.mcu, 0.0);
    let end = spans * physics::SPAN;
    let mut seen = Vec::new();
    let mut last = None;
    while bench.ticks < end {
        if bench.ticks == at {
            bench.chip.mcu.periph_write(CCR4, 4, 1000);
        }
        if bench.ticks == at + length {
            bench.chip.mcu.periph_write(CCR4, 4, 0);
        }
        bench.advance_motion(true);
        let body = bench.world.body.as_ref().unwrap();
        if body.next != last {
            last = body.next;
            seen.push(body.duty);
        }
        let edges = [at, at + length].into_iter().filter(|&t| t > bench.ticks);
        let deadline = edges.fold(bench.deadline(end).min(bench.ticks + 128), u64::min);
        assert!(deadline > bench.ticks);
        bench.ticks = deadline;
    }
    seen
}

#[test]
fn a_short_pulse_drives_by_its_length_wherever_it_falls_against_the_grid() {
    const PULSE: u64 = 43_200; // 0.6 ms
                               // The times a span's duty is the mean over end a lead before its
                               // boundaries: offsets are from such an end.
    let wanted = PULSE as f64 / physics::SPAN as f64;
    let grid = 10 * physics::SPAN - ACTUATION_LEAD;
    for offset in [
        0,
        1_000,
        72_000,
        100_000,
        physics::SPAN - PULSE,
        physics::SPAN - PULSE + 1,
        150_000,
        physics::SPAN - 1,
    ] {
        let seen = applied(grid + offset, PULSE, 14);
        let sum: f64 = seen.iter().map(|d| d[0]).sum();
        assert!(
            (sum - wanted).abs() < 1e-12,
            "offset {offset}: {sum} vs {wanted}, {seen:?}"
        );
        assert!(seen
            .iter()
            .all(|d| d[1] == 0.0 && d[0] >= 0.0 && d[0] <= wanted + 1e-12));
        // At most two spans see it: the one after the span that holds
        // the pulse, and the one after that when it straddles a boundary.
        let driven: Vec<usize> = (0..seen.len()).filter(|&k| seen[k][0] != 0.0).collect();
        let first = 11 + usize::from(offset + PULSE > physics::SPAN && offset < physics::SPAN);
        let straddles = offset + PULSE > physics::SPAN;
        assert_eq!(
            driven,
            if straddles {
                vec![first - 1, first]
            } else {
                vec![first]
            },
            "offset {offset}: {seen:?}"
        );
    }
}

#[test]
fn a_pulse_across_a_boundary_is_split_by_time_in_the_bench() {
    const PULSE: u64 = 43_200;
    // 0.2 ms before the end of the time that the span at 12 spans is the
    // mean over.
    let before = 14_400;
    let seen = applied(11 * physics::SPAN - ACTUATION_LEAD - before, PULSE, 14);
    let part = |ticks: u64| ticks as f64 / physics::SPAN as f64;
    // Spans start at boundary k; the pulse lies in the times averaged for
    // spans 11 and 12 and is applied there.
    assert_eq!(seen[11][0], part(before));
    assert!((seen[12][0] - part(PULSE - before)).abs() < 1e-15);
    assert!(seen
        .iter()
        .enumerate()
        .all(|(k, d)| matches!(k, 11 | 12) || *d == [0.0; 2]));
}

/// A sink the test can read back.
#[derive(Clone, Default)]
struct Sink(std::sync::Arc<std::sync::Mutex<Vec<u8>>>);

impl std::io::Write for Sink {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(bytes);
        Ok(bytes.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

#[test]
fn robot_live_concurrent_reader_changes_no_board_events_or_output_bytes() {
    use std::{sync::mpsc, thread};

    let trial = |slot: Option<&latest_io::Slot>| {
        let (mut bench, sink) = traced_bench();
        fit_imu(&mut bench);
        let end = 800 * physics::SPAN;
        while bench.ticks < end {
            bench.advance_motion(true);
            if bench.ticks % (4 * physics::SPAN) == 0 {
                let (g, a) = bench.world.imu().unwrap().raw;
                bench.chip.with_imu("imu", |imu| imu.load(g, a));
            }
            if let Some(slot) = slot {
                if let Some(row) = bench.take_robot_live() {
                    if row.sequence == 1 {
                        slot.begin(row.run);
                    }
                    slot.publish(row);
                }
            }
            bench.watch_pins();
            bench.ticks = bench.deadline(end);
        }
        assert_eq!(bench.motion.as_ref().unwrap().inputs.bumper(), 3);
        let trace = sink.0.lock().unwrap().clone();
        (bench.events, trace)
    };

    let without = trial(None);
    // A private slot keeps other tests' simultaneous workers independent.
    let slot = &latest_io::Slot::default();
    let with = thread::scope(|scope| {
        let (hold, done) = mpsc::channel::<()>();
        let reader = scope.spawn(move || {
            let mut copies = 0;
            while let Err(mpsc::TryRecvError::Empty) = done.try_recv() {
                if let Some(row) = slot.read() {
                    assert_eq!(row.ticks, (row.sequence - 1) * physics::SPAN);
                    copies += 1;
                }
            }
            copies
        });
        let output = trial(Some(slot));
        drop(hold);
        assert!(reader.join().unwrap() > 0);
        output
    });
    assert_eq!(slot.read().unwrap().sequence, 800);
    assert_eq!(with, without);
}

#[test]
fn the_duty_trace_belongs_to_its_bench() {
    let ((mut traced, sink), mut quiet) = (traced_bench(), bench());
    // A second traced bench with its own sink must not see these lines.
    let (_third, other) = traced_bench();
    run(&mut traced, 30 * physics::SPAN);
    run(&mut quiet, 30 * physics::SPAN);
    let text = String::from_utf8(sink.0.lock().unwrap().clone()).unwrap();
    assert!(text.starts_with("DUTY_TRACE v1 "), "{text}");
    assert!(text
        .lines()
        .nth(1)
        .unwrap()
        .starts_with("DUTY_FIRST tick=0"));
    assert!(
        text.lines().filter(|l| l.starts_with("S ")).count() >= 25,
        "{text}"
    );
    assert!(other.0.lock().unwrap().is_empty());
    // The untraced bench ran the same physics: same pose as the traced.
    let pose = |b: &mut McuHalf| b.world.snapshot(b.ticks).pose;
    assert_eq!(pose(&mut traced), pose(&mut quiet));
}

/// A bench without a scene whose drive registers follow `writes`
/// (tick, address, value), traced, run to `end`; the trace it printed.
fn recorded(writes: &[(u64, u32, u32)], end: u64) -> String {
    let (mut bench, sink) = traced_bench();
    // Without a scene, bench() has attached none: this is the bench as
    // `applied` has it, with the left bridge at 0.
    power(&bench.chip.mcu, 0.0);
    let mut pending = writes.iter().peekable();
    while bench.ticks < end {
        while pending.peek().is_some_and(|w| w.0 <= bench.ticks) {
            let &(_, address, value) = pending.next().unwrap();
            bench.chip.mcu.periph_write(address, 4, value);
        }
        bench.advance_motion(true);
        let edge = pending.peek().map_or(end, |w| w.0);
        let deadline = bench
            .deadline(end)
            .min(bench.ticks + 128)
            .min(edge.max(bench.ticks + 1));
        bench.ticks = deadline;
    }
    let text = String::from_utf8(sink.0.lock().unwrap().clone()).unwrap();
    text
}

/// Two 0.6 ms pulses with the wheels turning against each other, as the
/// dock's: one inside a span and one across a boundary, then about
/// a second of driving that changes its duty.
fn scenario() -> (Vec<(u64, u32, u32)>, u64) {
    const CCR3: u32 = 0x4000_043c;
    const CCR4: u32 = 0x4000_0440;
    const ODR: u32 = 0x4001_180c;
    let span = physics::SPAN;
    let mut writes = Vec::new();
    for start in [10 * span + 40_000, 30 * span - 14_400] {
        writes.extend([(start, ODR, 0x90), (start, CCR3, 1000), (start, CCR4, 1000)]);
        writes.extend([
            (start + 43_200, CCR3, 0),
            (start + 43_200, CCR4, 0),
            (start + 43_200, ODR, 0x80),
        ]);
    }
    let drive = [
        (50, 500, 500),
        (150, 700, 400),
        (250, 200, 200),
        (310, 0, 0),
    ];
    for (span_no, left, right) in drive {
        writes.extend([
            (span_no * span + 5_000, CCR4, left),
            (span_no * span + 5_000, CCR3, right),
        ]);
    }
    (writes, 340 * span)
}

/// The fixture: `SWEEPERSIM_WRITE_DUTY_FIXTURE=FILE cargo test ... -- --ignored`
/// records the scenario into FILE; the committed one has no private data.
#[test]
#[ignore]
fn write_the_duty_trace_fixture() {
    let path =
        std::env::var("SWEEPERSIM_WRITE_DUTY_FIXTURE").expect("SWEEPERSIM_WRITE_DUTY_FIXTURE=FILE");
    let (writes, end) = scenario();
    std::fs::write(path, recorded(&writes, end)).unwrap();
}

#[test]
fn a_recorded_trace_replays_to_the_printed_pose() {
    let (writes, end) = scenario();
    let trace = recorded(&writes, end);
    let report =
        crate::physics::duty_replay::replay(&trace, None, crate::description::s50().clone())
            .unwrap();
    assert_eq!(report.mismatches, 0, "{report:?}");
    assert!(report.spans >= 330 && report.elided > 0, "{report:?}");
    // The pose does move: the pulses twist the robot, the drive moves it.
    let last = trace
        .lines()
        .filter(|l| l.starts_with("S "))
        .last()
        .unwrap();
    let f: Vec<&str> = last.split(' ').collect();
    assert!(f[4].parse::<f64>().unwrap().abs() > 0.05, "{last}");
    // Different duty, different poses.
    // Change an applied duty, not the next window's diagnostic mean.
    let line = trace
        .lines()
        .find(|line| {
            let mut fields = line.split_ascii_whitespace();
            fields.next() == Some("S")
                && fields.nth(1) == Some("0.7")
                && fields.next() == Some("0.4")
        })
        .unwrap();
    let other = trace.replacen(line, &line.replacen(" 0.7 0.4 ", " 0.7 0.41 ", 1), 1);
    assert_ne!(other, trace);
    assert!(
        crate::physics::duty_replay::replay(&other, None, crate::description::s50_tyres_centred())
            .unwrap()
            .mismatches
            > 0
    );
}

#[test]
#[cfg_attr(
    debug_assertions,
    ignore = "fixture recorded with the release profile: unoptimised builds differ in the last printed digit (sin_cos is lowered differently); run with --release"
)]
fn the_committed_trace_replays_to_the_printed_pose() {
    let trace = include_str!("../../../../../testdata/duty-trace-bench.txt");
    let report =
        crate::physics::duty_replay::replay(trace, None, crate::description::s50_tyres_centred())
            .unwrap();
    #[cfg(not(any(
        all(target_arch = "x86_64", target_os = "windows", target_env = "msvc"),
        all(target_arch = "x86_64", target_os = "linux", target_env = "gnu")
    )))]
    assert_eq!(report.mismatches, 0, "{report:?}");
    #[cfg(all(target_arch = "x86_64", target_os = "windows", target_env = "msvc"))]
    {
        // Exact pose text from the same trace on the original engine
        // under MSVC. Also bound drift from the macOS recording (m, rad).
        assert_eq!(report.printed_poses, 0x4cef_b9c9_b753_c989, "{report:?}");
        let [x, y, yaw] = report.max_deviation;
        assert!(x < 1.1e-6 && y < 0.71e-6 && yaw < 5e-6, "{report:?}");
    }
    #[cfg(all(target_arch = "x86_64", target_os = "linux", target_env = "gnu"))]
    {
        // Same reference file and exact printed-pose check on Fedora x86_64.
        assert_eq!(report.printed_poses, 0xfe17_337c_ef79_1744, "{report:?}");
        let [x, y, yaw] = report.max_deviation;
        assert!(x < 0.61e-6 && y < 0.56e-6 && yaw < 5.6e-6, "{report:?}");
    }
    assert!(report.spans >= 330, "{report:?}");
    // What the fixture covers: both pulses and the drive.
    let spans: Vec<Vec<&str>> = trace
        .lines()
        .filter(|l| l.starts_with("S "))
        .map(|l| l.split(' ').collect())
        .collect();
    assert!(
        spans
            .iter()
            .any(|f| f[1] == "1800000" || f[1].starts_with("1800")),
        "pulse 1"
    );
    assert!(
        spans.iter().filter(|f| f[2] != "0" && f[2] != "-1").count() > 200,
        "drive"
    );
}

#[test]
fn a_constant_duty_reaches_the_physics_unchanged() {
    let mut bench = bench();
    let mut seen = Vec::new();
    let mut last = None;
    while bench.ticks < 40 * physics::SPAN {
        bench.advance_motion(true);
        let body = bench.world.body.as_ref().unwrap();
        if body.next != last {
            last = body.next;
            seen.push(body.duty);
        }
        let deadline = bench.deadline(40 * physics::SPAN).min(bench.ticks + 128);
        bench.ticks = deadline;
    }
    assert!(
        seen.len() >= 40 && seen.iter().all(|d| *d == [0.6; 2]),
        "{seen:?}"
    );
}

#[test]
fn attach_clearance_uses_the_board_profiles_collision_height() {
    let soft = std::env::temp_dir().join(format!("clearance-{}.xml", std::process::id()));
    std::fs::write(
        &soft,
        r#"<soft><upholstery center="1.5 1.5 0.20" size="1 1 0.10"/></soft>"#,
    )
    .unwrap();
    let ground = crate::scene::geometry_files::GroundSpec {
        soft: Some(soft.clone()),
        ..Default::default()
    };
    let attach = |robot| {
        let mut b = McuHalf::for_robot(robot).unwrap();
        b.chip.boot(&[], 64);
        b.attach_scene((3, 3, 1.), ".........", [1.5, 1.5, 0.], None, &ground)
    };
    // A 15 cm gap admits the regular body. Raise only the test profile's
    // collision volume, retaining the same radius, start and room.
    let mut high = crate::description::resolve_value("roborock_s50")
        .unwrap()
        .robot;
    high.model.links[0].pose[2] += 0.12;
    let result = attach(high.into());
    let regular = attach(crate::description::s50().clone());
    std::fs::remove_file(soft).unwrap();
    regular.unwrap();
    assert_eq!(
        result.unwrap_err().to_string(),
        "scene start overlaps obstacle or boundary"
    );
}

#[test]
fn a_scene_with_a_mesh_is_refused_where_the_body_has_no_room() {
    let dir = std::env::temp_dir().join(format!("sweepersim attach mesh {}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let grid = ".".repeat(40 * 40);
    // A 2 m floor and a box 0.5 m wide, 0.2 m high, from x = 1.25 m.
    let quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| {
        [[a, b, c], [a, c, d]].map(|t| {
            t.iter()
                .flatten()
                .map(|v| v.to_string())
                .collect::<Vec<_>>()
                .join(" ")
        })
    };
    let floor = quad([0., 0., 0.], [2., 0., 0.], [2., 2., 0.], [0., 2., 0.]);
    let (x0, x1, y0, y1, h) = (1.25, 1.75, 0.75, 1.25, 0.2);
    let mut walls = Vec::new();
    walls.extend(quad([x0, y0, 0.], [x0, y1, 0.], [x0, y1, h], [x0, y0, h]));
    walls.extend(quad([x1, y0, 0.], [x1, y0, h], [x1, y1, h], [x1, y1, 0.]));
    walls.extend(quad([x0, y0, 0.], [x0, y0, h], [x1, y0, h], [x1, y0, 0.]));
    walls.extend(quad([x0, y1, 0.], [x1, y1, 0.], [x1, y1, h], [x0, y1, h]));
    walls.extend(quad([x0, y0, h], [x0, y1, h], [x1, y1, h], [x1, y0, h]));
    let mesh = dir.join("box.mesh");
    std::fs::write(
        &mesh,
        format!(
            "mesh1 40 40 0.05 {grid}\n2\n{}\n{}\n{}\n0\n",
            floor.join("\n"),
            walls.len(),
            walls.join("\n")
        ),
    )
    .unwrap();
    let ground = crate::scene::geometry_files::GroundSpec {
        mesh: Some(mesh),
        surface: None,
        soft: None,
        dock: None,
    };
    let mut bench = McuHalf::default();
    bench.chip.boot(&[], 64);
    bench.drive(0.0, 0.0);
    // The shell would reach into the box.
    let refused = bench
        .attach_scene((40, 40, 0.05), &grid, [1.1, 1.0, 0.0], None, &ground)
        .unwrap_err();
    assert_eq!(
        refused.to_string(),
        "scene start overlaps obstacle or boundary"
    );
    assert!(!bench.world.has_room());
    // Clear of it, the scene attaches; the grid alone has no such check.
    bench
        .attach_scene((40, 40, 0.05), &grid, [0.6, 1.0, 0.0], None, &ground)
        .unwrap();
    assert!(bench.world.has_room());
    bench
        .attach_scene(
            (40, 40, 0.05),
            &grid,
            [1.1, 1.0, 0.0],
            None,
            &Default::default(),
        )
        .unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
}
