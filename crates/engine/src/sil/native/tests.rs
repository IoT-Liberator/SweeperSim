// SPDX-License-Identifier: Apache-2.0
use super::*;

use crate::sil::names::Sink;
use sweepersim_sil::stream::{decode, decode_command, encode, encode_frame};
use std::sync::atomic::{AtomicU64, Ordering};

fn run_test_stream(
    ticks: u64,
    press: Option<(u64, u64)>,
    step: impl FnMut(&Sensors, &Actuation) -> Result<Actuation, String> + Send + 'static,
) -> Result<[f64; 3], String> {
    let robot = Graph::resolve(Some("roborock_s50"))?;
    run_stream(&robot, &room(), ticks, press, step)
}

fn room() -> String {
    format!("lidar 40 40 0.1 2 2 0 {}", ".".repeat(1600))
}

#[test]
fn synthetic_stream_receives_the_s50_scanner_and_owns_both_wheels() {
    let count = Arc::new(AtomicU64::new(0));
    let calls = count.clone();
    let mut bins = [false; 360];
    let pose = run_test_stream(
        600,
        Some((0, 150)),
        move |s, request| {
            let i = calls.fetch_add(1, Ordering::Relaxed);
            assert_eq!(s.tick, i * 72000);
            assert_eq!(s.keys, u32::from(i < 150));
            assert_eq!(s.dt, 0.001);
            assert_eq!(request.flags, 0);
            let frame = encode_frame(s, request);
            let (roundtrip, cmd) = decode(&frame).unwrap();
            assert_eq!(encode_frame(&roundtrip, &cmd), frame);
            for ray in &roundtrip.rays[..roundtrip.ray_count as usize] {
                bins[ray.bin as usize] = true;
            }
            if i == 599 {
                assert!(bins.iter().all(|&b| b));
            }
            let reply = Actuation {
                flags: 1,
                duty: [0.3, 0.3],
                ..Default::default()
            };
            Ok(decode_command(&encode(&reply)).unwrap())
        },
    )
    .unwrap();
    assert_eq!(count.load(Ordering::Relaxed), 600);
    assert!(pose[0] > 2.0);
}

#[test]
fn closing_the_output_stops_at_the_first_missing_reply() {
    let n = Arc::new(AtomicU64::new(0));
    let calls = n.clone();
    let error = run_test_stream(100, None, move |_, _| {
        if calls.fetch_add(1, Ordering::Relaxed) == 7 {
            return Err("transport EOF during frame 8".into());
        }
        Ok(Actuation {
            flags: 1,
            duty: [0.3, 0.3],
            ..Default::default()
        })
    })
    .unwrap_err();
    assert_eq!(error, "transport EOF during frame 8");
    assert_eq!(n.load(Ordering::Relaxed), 8);
    assert!(run_direct("roborock_s50", &room(), 1, None, |_, _| panic!(
        "wrong graph"
    ))
    .is_err());
    assert_eq!(
        run_test_stream(1, None, |_, _| Ok(
            Actuation {
                flags: 1,
                duty: [f64::NAN, 0.],
                ..Default::default()
            }
        ))
        .unwrap_err(),
        "invalid stream actuation"
    );
}

#[test]
fn scheduled_start_uses_the_same_half_open_interval_as_the_cli() {
    let calls = Arc::new(AtomicU64::new(0));
    let pressed = calls.clone();
    run_test_stream(
        1250,
        Some((200, 200)),
        move |s, _| {
            let expected = (14_400_000..28_800_000).contains(&s.tick);
            assert_eq!(s.keys, u32::from(expected));
            if s.keys != 0 {
                pressed.fetch_add(1, Ordering::Relaxed);
            }
            Ok(Actuation::default())
        },
    )
    .unwrap();
    assert_eq!(calls.load(Ordering::Relaxed), 200);
}


#[test]
fn scene_command_round_trip() {
    let scene = SceneSpec::parse("lidar 2 1 0.5 0.25 0.25 1.5 .. 0 1 2 1").unwrap();
    assert_eq!((scene.width, scene.height, scene.cell), (2, 1, 0.5));
    assert_eq!(scene.start, [0.25, 0.25, 1.5]);
    assert_eq!(scene.edge, Some([0.0, 1.0, 2.0, 1.0]));
    assert_eq!(SceneSpec::parse("lidar 1 1 1 0 0 0 .").unwrap().edge, None);
    for bad in ["", "scene 1 1 1 0 0 0 .", "lidar 1 1 1 0 0 0", "lidar 1 1 1 0 0 0 . 1 2 3 4 5"] {
        assert!(SceneSpec::parse(bad).is_err(), "{bad}");
    }
}

#[test]
fn cap_holes_reach_the_firmware_as_timestamped_missing_echoes() {
    for (id, count, missing) in [("roborock_s50", 360, 21)] {
        let robot = crate::robot::resolve_value(id).unwrap().robot;
        let scanner = robot.scanner();
        let mut scan = lidar::Lidar::new(5,5,1.,"######...##...##...######",
            [2.5,2.5,0.],0,[0.;3]).unwrap().with_sensor(scanner)
            .with_ground_for(&crate::scene::geometry_files::GroundSpec::default(), &robot).unwrap();
        scan.advance((72e6 / scanner.hz).ceil() as u64, |_| lidar::Placement::level([0.;3], scanner.forward));
        let (_, rows) = scan.take_delta();
        assert_eq!(rows.len(), count);
        let mut input = Sensors::default();
        let mut misses = 0;
        for batch in rows.chunks(3) {
            super::deliver(batch, &mut input, scanner).unwrap();
            assert_eq!(input.ray_count as usize, batch.len());
            for (src, delivered) in batch.iter().zip(input.rays.iter()) {
                assert_eq!((src.tick, src.bin), (delivered.tick, u64::from(delivered.bin)));
                if delivered.metres == 0. { misses += 1; }
                assert_eq!(src.blocked, delivered.metres == 0.);
            }
        }
        assert_eq!(misses, missing);
    }
}

#[test]
fn rays_reach_the_libraries_as_local_bearings() {
    let ray = |bin: u64, distance: f64| lidar::Ray {
        blocked: false,
        tick: 40_000 * (bin + 1), bin, origin: [0.0; 2], end: [1.0, 0.0], distance,
    };
    let mut sensors = Sensors::default();
    let deliver = |rays: &[lidar::Ray], s: &mut Sensors| super::deliver(rays, s, lidar::Sensor::REFERENCE);
    deliver(&[ray(0, 1.5), ray(90, 0.0)], &mut sensors).unwrap();
    assert_eq!(sensors.ray_count, 2);
    assert_eq!((sensors.rays[1].bin, sensors.rays[1].metres), (90, 0.0));
    assert!((sensors.rays[0].angle + 98.4f64.to_radians()).abs() < 1e-15);
    assert!(deliver(&[ray(360, 1.0)], &mut sensors).is_err());
    assert!(deliver(&[ray(1, 6.5)], &mut sensors).is_err());
    assert!(deliver(&vec![ray(1, 1.0); 9], &mut sensors).is_err());
    let mut row = String::new();
    ray_row(&ray(3, 0.25), &mut row);
    assert_eq!(row, "[160000,3,0.00000000,0.00000000,1.00000000,0.00000000,0.25]");
}

/// The engine with one library of `tests/firmware` as the whole S50, in a
/// walled 4 x 3 m room, at its middle and turned by 0.3 rad.
fn firmware_engine(name: &str) -> (Engine, Arc<crate::robot::Robot>) {
    let robot = crate::robot::s50().clone();
    let library = crate::sil::firmware::test_library(name);
    let wall = "#".repeat(80);
    let grid = wall.clone() + &format!("#{}#", ".".repeat(78)).repeat(58) + &wall;
    let spec = SceneSpec::parse(&format!("lidar 80 60 0.05 2 1.5 0.3 {grid}")).unwrap();
    let engine = Engine::open(&Graph::whole(robot.clone(), library.clone()), &spec, None).unwrap();
    std::fs::remove_file(library).unwrap();
    (engine, robot)
}

/// The header's formula, with the robot's figures, puts every return on a wall.
#[test]
fn a_ray_ends_on_the_wall() {
    let (mut engine, robot) = firmware_engine("scan");
    let figures = crate::sil::names::figures(&robot, Role::Both, &[]);
    let figure = |name: &str| figures.iter().find(|f| f.0 == name).unwrap().2;
    let (mut hits, mut worst) = (0, 0.0_f64);
    for _ in 0..1500 {
        engine.tick().unwrap();
        let [x0, y0, turn] = engine.pose();
        for ray in engine.beams.iter().filter(|ray| ray.metres > 0.0) {
            let a = ray.angle;
            let lens = a + figure("lidar.lens_angle");
            let x = figure("lidar.x") - figure("lidar.lens_offset") * lens.cos() + ray.metres * a.cos();
            let y = figure("lidar.y") - figure("lidar.lens_offset") * lens.sin() + ray.metres * a.sin();
            let (x, y) = (x0 + x * turn.cos() - y * turn.sin(), y0 + x * turn.sin() + y * turn.cos());
            // The inner faces of the walls.
            let off = (x - 0.05).abs().min((x - 3.95).abs()).min((y - 0.05).abs()).min((y - 2.95).abs());
            (hits, worst) = (hits + 1, worst.max(off));
        }
    }
    assert!(hits > 1000 && worst < 0.001, "{hits} returns, {worst} m off a wall");
}

/// Outputs hold until changed; a halt drives nothing and then they are back.
#[test]
fn a_halted_processor_drives_nothing_then_goes_on() {
    use crate::physics::disturbances::Disturbance::Halt;
    let (mut engine, _) = firmware_engine("set_once");
    let duty = |engine: &mut Engine| {
        (0..5).map(|_| engine.tick().unwrap().duty).last().unwrap()
    };
    assert_eq!(duty(&mut engine), [0.3, 0.3]);
    engine.disturb(Halt { slot: 0, on: true }).unwrap();
    assert_eq!(duty(&mut engine), [0.0, 0.0]);
    engine.disturb(Halt { slot: 0, on: false }).unwrap();
    assert_eq!(duty(&mut engine), [0.3, 0.3]);
    // The library is the whole robot: either processor's halt holds it.
    engine.disturb(Halt { slot: 1, on: true }).unwrap();
    assert_eq!(duty(&mut engine), [0.0, 0.0]);
}

/// One file in both slots: the navigating one prints what the motion one sends,
/// byte by byte as the wire brings it.
#[test]
fn two_libraries_talk_through_their_ports() {
    let robot = crate::robot::s50().clone();
    let library = crate::sil::firmware::test_library("talk");
    let graph = Graph::new(robot, Some(library.clone()), library.clone()).unwrap();
    let mut engine = Engine::open(&graph, &SceneSpec::parse(&room()).unwrap(), None).unwrap();
    std::fs::remove_file(library).unwrap();
    let mut printed = Vec::new();
    for ms in 0..60 {
        engine.tick().unwrap();
        printed.extend(engine.take_console(false).into_iter().map(|(who, line)| (ms, who, String::from_utf8(line).unwrap())));
    }
    // 300 bytes at 115200 baud take 26.04 ms.
    assert_eq!(printed, [(27, "ap".to_string(), "@phase 300 bytes from mcu".to_string())]);
}

/// What two libraries were given and answered replays into them, byte for byte.
#[test]
fn a_recording_of_firmware_replays() {
    let robot = crate::robot::s50().clone();
    let library = crate::sil::firmware::test_library("talk");
    let file = library.with_extension("rec");
    let mut graph = Graph::new(robot, Some(library.clone()), library.clone()).unwrap();
    graph.record =
        Some(crate::host::RecordInputs { path: file.clone(), from_ms: 0, to_ms: None, max_bytes: 1 << 20, slot: None });
    let mut engine = Engine::open(&graph, &SceneSpec::parse(&room()).unwrap(), None).unwrap();
    for _ in 0..60 {
        engine.tick().unwrap();
    }
    drop(engine);
    let report = replay::replay(&file, &library, Some(&library)).unwrap();
    assert_eq!((report.steps, report.compared, report.first, report.warnings), (60, 120, None, Vec::new()));
    assert!(report.header.iter().any(|(key, value)| key == "slots" && value == "ap:2,mcu:1"));
    std::fs::remove_file(library).unwrap();
    std::fs::remove_file(file).unwrap();
}

/// Every output drives its own field and no other.
#[test]
fn each_output_drives_its_own_field() {
    let value = |sink| match sink {
        Sink::WheelDuty(side) => 0.11 + side as f64 / 100.0,
        Sink::MainBrush => 0.13,
        Sink::SideBrush => 0.14,
        Sink::Fan => 0.15,
        Sink::Lidar => 0.16,
        Sink::ChargerGate => 1.0,
        Sink::ChargerCurrent => 1.7,
        Sink::Led(i) => 0.2 + i as f64 / 100.0,
    };
    let driven = commands(|sink| Some(value(sink)));
    let board = driven.board.unwrap();
    assert_eq!((driven.motors.duty, driven.motors.flags, driven.scanner), ([0.11, 0.12], 1, Some(0.16)));
    assert_eq!((board.main_brush, board.side_brush, board.fan), (0.13, 0.14, 0.15));
    assert_eq!((board.flags, board.charge_current_a, board.led), (io_abi::CHARGE_ENABLE, 1.7, std::array::from_fn(|i| value(Sink::Led(i)))));
}
