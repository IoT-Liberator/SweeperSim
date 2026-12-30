// SPDX-License-Identifier: Apache-2.0
//! Soft bodies in the worker's world.

use super::*;

#[test]
fn no_soft_file_builds_the_same_ordered_grid_world() {
    // Compare with the static builder directly, bypassing the optional
    // furniture path. Both workers start from a freshly settled robot.
    let scan = || lidar::Lidar::new(80, 80, 0.05, &room(80, 80), [1., 2., 0.4], 0, [0.; 3]).unwrap();
    let mut before = Worker::new();
    before.lidar = Some(scan());
    before.build_static_scene();
    let mut loaded = Worker::new();
    loaded.handle(Request::LoadLidar(Box::new(scan())));
    loaded.dynamics.assert_same_grid_world(&before.dynamics);
    assert_eq!(loaded.walls, before.walls);
    assert!(loaded.lidar.as_ref().unwrap().skins.is_empty());
}

fn room_with_sack() -> lidar::Lidar {
    let mut scan = sack_room();
    scan.furnishings = crate::physics::soft::parse(r#"<soft><sack center="2 1.8 0.25" size="1 1 0.64" /></soft>"#).unwrap();
    scan
}

#[test]
fn soft_world_switches_and_scanner_follow_the_same_body_across_resets() {
    let mut w = Worker::new();
    w.handle(Request::LoadLidar(Box::new(room_with_sack())));
    let ahead = |w: &Worker| w.lidar.as_ref().unwrap().ahead().end[1];
    let first = ahead(&w);
    assert!((1.33..1.43).contains(&first), "wrong initial surface {first}");
    let clear = |w: &Worker| w.lidar.as_ref().unwrap().ir_clear(w.clock, [0., 0., 0.25], [0.34, 0., 0.25]);
    assert!(!clear(&w));
    let mut now = 0;
    let events = steps(&mut w, &mut now, 850, [0.65; 2]);
    assert!(events
        .iter()
        .any(|e| matches!(e.signal, Signal::Bumper { closed: true, .. })));
    w.flush(now);
    let shifted = w.lidar.as_ref().unwrap().skins[0].pose.translation;
    assert!(shifted.y > 1.8 && ahead(&w) > first);
    assert!(clear(&w), "IR must use the current skin pose");
    w.handle(Request::Reset { keep: true, edge: None });
    assert_eq!(w.lidar.as_ref().unwrap().skins[0].pose.translation, shifted);
    w.handle(Request::Reset {
        keep: false,
        edge: None,
    });
    assert!((w.lidar.as_ref().unwrap().skins[0].pose.translation.y - 1.8).abs() < 1e-12);
    assert_eq!(w.dynamics.soft_stats(0).dent, 0.);
    w.handle(Request::LoadLidar(Box::new(sack_room())));
    assert!(w.dynamics.furnishings.is_empty() && ahead(&w) > 3.9);
}

#[test]
fn hammering_the_soft_view_leaves_identical_worker_state_bytes() {
    use crate::observe::soft_skin::STRIDE;
    use std::io::Write;
    // Both runs publish, only the second has a reader.
    let trial = |busy: bool| {
        thread::scope(|scope| {
            let mut w = Worker::new();
            let readouts = std::sync::Arc::<Readouts>::default();
            start_viewer(&mut w, &readouts, false);
            let (run, epoch) = w.truth.identity();
            w.handle(Request::LoadLidar(Box::new(room_with_sack())));
            w.handle(Request::SetTable {
                at: 0,
                table: lidar::Table {
                    driven: true,
                    rpm: 300.0,
                    start: None,
                },
            });
            let faces = w.lidar.as_ref().unwrap().skins[0].faces.len();
            let (hold, done) = mpsc::channel::<()>();
            let reader = busy.then(|| {
                let (ready, wait) = mpsc::sync_channel(0);
                let readouts = readouts.clone();
                let reader = scope.spawn(move || {
                    let mut out = vec![0.; STRIDE * faces];
                    assert_eq!(readouts.skin.read(run, epoch, &mut out), faces as i32);
                    let initial = out.clone();
                    ready.send(()).unwrap();
                    let mut copies = 0;
                    while let Err(mpsc::TryRecvError::Empty) = done.try_recv() {
                        if readouts.skin.read(run, epoch, &mut out) == faces as i32 {
                            copies += 1;
                        }
                    }
                    assert_eq!(readouts.skin.read(run, epoch, &mut out), faces as i32);
                    assert!(out != initial, "the reader never received a changed skin");
                    copies
                });
                wait.recv().unwrap();
                reader
            });
            let mut bytes = Vec::new();
            let mut pressed = false;
            for step in 0..600 {
                let mut tick = w.tick(step * SPAN, [0.65; 2], true, [false; 2], false, true);
                // The viewer's row names its own run.
                tick.live = None;
                let s = w.dynamics.state();
                let stats = w.dynamics.soft_stats(0);
                pressed |= stats.bumper > 0. && stats.dent > 0.;
                // Include every sensor reply and link reading, plus the raw
                // pose, velocity and vertex bits, without struct padding.
                writeln!(bytes, "{tick:?} {s:?} {stats:?}").unwrap();
                w.dynamics.append_mechanical_state(&mut bytes);
            }
            drop(hold);
            if let Some(reader) = reader {
                let copies = reader.join().unwrap();
                assert!(copies > 0);
                println!("soft view: {copies} concurrent copies, {} worker bytes", bytes.len());
            }
            assert!(pressed);
            bytes
        })
    };
    let quiet = trial(false);
    let busy = trial(true);
    assert_eq!(quiet.len(), busy.len());
    assert_eq!(
        quiet.iter().zip(&busy).position(|(a, b)| a != b),
        None,
        "first differing byte"
    );
}
