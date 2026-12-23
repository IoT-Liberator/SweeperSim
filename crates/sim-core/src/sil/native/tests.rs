// SPDX-License-Identifier: Apache-2.0
use super::*;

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
