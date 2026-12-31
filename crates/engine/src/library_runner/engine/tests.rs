// SPDX-License-Identifier: Apache-2.0
use super::*;

use crate::library_runner::names::Sink;

fn room() -> String {
    format!("lidar 40 40 0.1 2 2 0 {}", ".".repeat(1600))
}

#[test]
fn cap_holes_reach_the_firmware_as_timestamped_missing_echoes() {
    for (id, count, missing) in [("roborock_s50", 360, 25)] {
        let robot = crate::description::resolve_value(id).unwrap().robot;
        let scanner = robot.scanner();
        let mut scan = lidar::Lidar::new(
            5,
            5,
            1.,
            "######...##...##...######",
            [2.5, 2.5, 0.],
            0,
            [0.; 3],
        )
        .unwrap()
        .with_sensor(scanner)
        .with_ground_for(&crate::scene::geometry_files::GroundSpec::default(), &robot)
        .unwrap();
        scan.advance((72e6 / scanner.hz).ceil() as u64, |_| {
            lidar::Placement::level([0.; 3], scanner.forward)
        });
        let (_, rows) = scan.take_delta();
        assert_eq!(rows.len(), count);
        let mut given = Vec::new();
        let mut misses = 0;
        for batch in rows.chunks(3) {
            given.clear();
            super::beams(batch, scanner, 0.0, &mut given).unwrap();
            assert_eq!(given.len(), batch.len());
            for (src, delivered) in batch.iter().zip(&given) {
                assert_eq!(crate::tick::ns(src.tick), delivered.time_ns);
                if delivered.metres == 0. {
                    misses += 1;
                }
                assert_eq!(src.blocked, delivered.metres == 0.);
            }
        }
        assert_eq!(misses, missing);
    }
}

#[test]
fn a_ray_out_of_the_scanners_range_is_refused() {
    let ray = |bin: u64, distance: f64| lidar::Ray {
        blocked: false,
        tick: 40_000 * (bin + 1),
        bin,
        origin: [0.0; 3],
        end: [1.0, 0.0, 0.0],
        distance,
        bend: Default::default(),
    };
    let beams =
        |rays: &[lidar::Ray]| super::beams(rays, lidar::Sensor::REFERENCE, 0.0, &mut Vec::new());
    beams(&vec![ray(1, 1.0); 9]).unwrap();
    assert!(beams(&[ray(360, 1.0)]).is_err());
    assert!(beams(&[ray(1, 6.5)]).is_err());
}

/// The engine with one library of `tests/firmware` as the whole S50, in a
/// walled 4 x 3 m room, at its middle and turned by 0.3 rad.
fn firmware_engine(name: &str) -> (Engine, Arc<crate::description::Robot>) {
    let mut robot = crate::description::s50().clone();
    // Exact ranges: what is asked is where the returns come from.
    Arc::make_mut(&mut robot)
        .lidar
        .as_mut()
        .expect("the S50's scanner")
        .noise = Default::default();
    let library = crate::library_runner::firmware::test_library(name);
    let wall = "#".repeat(80);
    let grid = wall.clone() + &format!("#{}#", ".".repeat(78)).repeat(58) + &wall;
    let spec = SceneSpec::parse(&format!("lidar 80 60 0.05 2 1.5 0.3 {grid}")).unwrap();
    let library_set =
        LibrarySet::of(robot.clone(), &[("all".to_string(), library.clone())]).unwrap();
    let engine = Engine::open(&library_set, &spec, None, None, Default::default()).unwrap();
    std::fs::remove_file(library).unwrap();
    (engine, robot)
}

/// The row has the codes the firmware is given at the board's pins.
#[test]
fn the_live_row_has_the_boards_codes() {
    let robot = crate::description::s50().clone();
    let library = crate::library_runner::firmware::test_library("set_once");
    let spec = SceneSpec::parse(&room()).unwrap();
    let library_set = LibrarySet::of(robot, &[("all".to_string(), library.clone())]).unwrap();
    let readouts: Arc<Readouts> = Default::default();
    let mut engine = Engine::open(&library_set, &spec, None, None, readouts.clone()).unwrap();
    std::fs::remove_file(library).unwrap();
    for _ in 0..50 {
        engine.tick().unwrap();
    }
    let row = readouts.live().expect("a live row");
    let signals = engine.board_signals();
    let pin = |name: &str| signals.iter().find(|s| &*s.0 == name).expect("a signal").2;
    assert_eq!(f64::from(row.wall), pin("wall_follow.code"));
    let floor = ["front_left", "front_right", "side_left", "side_right"];
    for (code, sensor) in row.cliff_adc.into_iter().zip(floor) {
        assert_eq!(
            f64::from(code),
            pin(&format!("cliff_{sensor}.code")),
            "{sensor}"
        );
    }
}

/// The header's formula, with the robot's figures, puts every return on a wall.
#[test]
fn a_ray_ends_on_the_wall() {
    let (mut engine, robot) = firmware_engine("scan");
    let figures = crate::library_runner::names::figures(&robot, &[]);
    let figure = |name: &str| figures.iter().find(|f| f.0 == name).unwrap().2;
    let (mut hits, mut worst) = (0, 0.0_f64);
    for _ in 0..1500 {
        engine.tick().unwrap();
        let [x0, y0, turn] = engine.pose();
        for ray in engine.beams.iter().filter(|ray| ray.metres > 0.0) {
            let a = ray.angle;
            let lens = a + figure("lidar.lens_angle");
            let x =
                figure("lidar.x") - figure("lidar.lens_offset") * lens.cos() + ray.metres * a.cos();
            let y =
                figure("lidar.y") - figure("lidar.lens_offset") * lens.sin() + ray.metres * a.sin();
            let (x, y) = (
                x0 + x * turn.cos() - y * turn.sin(),
                y0 + x * turn.sin() + y * turn.cos(),
            );
            // The inner faces of the walls.
            let off = (x - 0.05)
                .abs()
                .min((x - 3.95).abs())
                .min((y - 0.05).abs())
                .min((y - 2.95).abs());
            (hits, worst) = (hits + 1, worst.max(off));
        }
    }
    assert!(
        hits > 1000 && worst < 0.001,
        "{hits} returns, {worst} m off a wall"
    );
}

/// Outputs hold until changed; a halt drives nothing and then they are back.
#[test]
fn a_halted_processor_drives_nothing_then_goes_on() {
    use crate::physics::disturbances::Disturbance::Halt;
    let (mut engine, _) = firmware_engine("set_once");
    let duty = |engine: &mut Engine| (0..5).map(|_| engine.tick().unwrap().duty).last().unwrap();
    assert_eq!(duty(&mut engine), [0.3, 0.3]);
    engine.disturb(Halt { slot: 0, on: true }).unwrap();
    assert_eq!(duty(&mut engine), [0.0, 0.0]);
    engine.disturb(Halt { slot: 0, on: false }).unwrap();
    assert_eq!(duty(&mut engine), [0.3, 0.3]);
    // The library is the whole robot: either processor's halt holds it.
    engine.disturb(Halt { slot: 1, on: true }).unwrap();
    assert_eq!(duty(&mut engine), [0.0, 0.0]);
}

/// The S50 with `library` in the slot of each processor.
fn pair(library: &std::path::Path) -> LibrarySet {
    let slots = ["ap", "mcu"].map(|slot| (slot.to_string(), library.to_path_buf()));
    LibrarySet::of(crate::description::s50().clone(), &slots).unwrap()
}

/// One file in both slots: the navigating one prints what the motion one sends,
/// byte by byte as the wire brings it.
#[test]
fn two_libraries_talk_through_their_ports() {
    let library = crate::library_runner::firmware::test_library("talk");
    let library_set = pair(&library);
    let mut engine = Engine::open(
        &library_set,
        &SceneSpec::parse(&room()).unwrap(),
        None,
        None,
        Default::default(),
    )
    .unwrap();
    std::fs::remove_file(library).unwrap();
    let mut printed = Vec::new();
    for ms in 0..60 {
        engine.tick().unwrap();
        printed.extend(
            engine
                .take_console(false)
                .into_iter()
                .map(|(who, line)| (ms, who, String::from_utf8(line).unwrap())),
        );
    }
    // 300 bytes at 115200 baud take 26.04 ms.
    assert_eq!(
        printed,
        [(
            27,
            "ap".to_string(),
            "@phase 300 bytes from mcu".to_string()
        )]
    );
}

/// What two libraries were given and answered replays into them, byte for byte.
#[test]
fn a_recording_of_firmware_replays() {
    let library = crate::library_runner::firmware::test_library("talk");
    let file = library.with_extension("rec");
    let mut library_set = pair(&library);
    library_set.record = Some(crate::host::RecordInputs {
        path: file.clone(),
        from_ms: 0,
        to_ms: None,
        max_bytes: 1 << 20,
        slot: None,
    });
    let mut engine = Engine::open(
        &library_set,
        &SceneSpec::parse(&room()).unwrap(),
        None,
        None,
        Default::default(),
    )
    .unwrap();
    for _ in 0..60 {
        engine.tick().unwrap();
    }
    drop(engine);
    let both = ["ap", "mcu"].map(|slot| (slot.to_string(), library.clone()));
    let report = replay::replay(&file, &both).unwrap();
    assert_eq!(
        (report.steps, report.compared, report.first, report.warnings),
        (60, 120, None, Vec::new())
    );
    assert!(report
        .header
        .iter()
        .any(|(key, value)| key == "slots" && value == "ap,mcu"));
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
    let board = driven.board;
    assert_eq!((driven.duty, driven.scanner), ([0.11, 0.12], Some(0.16)));
    assert_eq!(
        (board.main_brush, board.side_brush, board.fan),
        (0.13, 0.14, 0.15)
    );
    assert_eq!(
        (board.flags, board.charge_current_a, board.led),
        (
            crate::pins::CHARGE_ENABLE,
            1.7,
            std::array::from_fn(|i| value(Sink::Led(i)))
        )
    );
}

/// The parts around the libraries are the world's, as on a board.
#[test]
fn a_library_run_keeps_its_parts_in_the_world() {
    use crate::{physics::disturbances::Disturbance::Part, session::Removable};
    let (mut engine, _) = firmware_engine("set_once");
    engine
        .disturb(Part {
            part: Removable::DustBin,
            fitted: false,
        })
        .unwrap();
    assert!(!engine.world.switches.fitted(Removable::DustBin) && engine.world.charging.is_some());
    let refused = engine
        .disturb(Part {
            part: Removable::MopCloth,
            fitted: true,
        })
        .unwrap_err();
    assert_eq!(
        refused.to_string(),
        "this robot has no switch for a mop cloth"
    );
}

/// A press of 200 ms from 200 ms is read for exactly those steps.
#[test]
fn a_press_is_held_for_its_half_open_interval() {
    let (mut engine, _) = firmware_engine("set_once");
    let mut held = Vec::new();
    for ms in 0..600 {
        if ms == 200 {
            engine.press(0, 200).unwrap();
        }
        if engine.tick().unwrap().seen.keys & 1 != 0 {
            held.push(ms);
        }
    }
    assert_eq!(held, (200..400).collect::<Vec<_>>());
}
