// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::f64::consts::{FRAC_PI_2, PI};

const DEG: f64 = PI / 180.0;

#[test]
fn cleaning_load_tracks_floor_below_each_sweep() {
    let mut w = Worker::new();
    let model = robot::active().motor_feedback.as_ref().unwrap().cleaning.unwrap();
    let flat = w.brush_contact(&model);
    assert!(flat.iter().all(|n| (0.5..1.5).contains(n)), "{flat:?}");
    w.dynamics.set_floor(Some(&[]));
    assert_eq!(w.brush_contact(&model), [0.; 2]);
    w.dynamics.set_floor(None);
    assert_eq!(w.brush_contact(&model), flat);
}

/// A walled room of `w` × `h` cells of 5 cm.
fn room(w: usize, h: usize) -> String {
    (0..h)
        .flat_map(|j| (0..w).map(move |i| (i, j)))
        .map(|(i, j)| if i == 0 || j == 0 || i == w - 1 || j == h - 1 { '#' } else { '.' })
        .collect()
}

/// A worker in a 4 m square room, the robot at `at` in map coordinates.
fn in_room(at: [f64; 3]) -> Worker {
    let mut w = Worker::new();
    let scan = lidar::Lidar::new(80, 80, 0.05, &room(80, 80), at, 0, [0.0; 3])
        .unwrap()
        .with_sensor(robot::active().scanner());
    w.handle(Request::LoadLidar(Box::new(scan)));
    w
}

fn steps(w: &mut Worker, now: &mut u64, spans: usize, duty: [f64; 2]) -> Vec<Event> {
    let mut events = Vec::new();
    for _ in 0..spans {
        let span = w.step(*now, duty);
        assert!(
            span.iter().all(|e| e.tick >= *now && e.tick < *now + SPAN),
            "{span:?} outside the span at {now}"
        );
        assert!(span.windows(2).all(|p| p[0].tick <= p[1].tick));
        events.extend(span);
        *now += SPAN;
    }
    events
}

fn channel(events: &[Event], pick: impl Fn(&Signal) -> Option<bool>) -> Vec<(u64, bool)> {
    events.iter().filter_map(|e| pick(&e.signal).map(|v| (e.tick, v))).collect()
}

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

fn sack_room() -> lidar::Lidar {
    lidar::Lidar::new(80, 80, 0.05, &room(80, 80), [2., 1., FRAC_PI_2], 0, [0.; 3]).unwrap()
}

fn room_with_sack() -> lidar::Lidar {
    let mut scan = sack_room();
    scan.furnishings = crate::physics::soft::parse(r#"<soft><sack center="2 1.8 0.25" size="1 1 0.64" /></soft>"#).unwrap();
    scan
}

#[test]
fn dock_front_stops_the_laser_and_bumper_in_grid_and_mesh_scenes() {
    for mesh in [false, true] {
        // The robot and dock point along opposite map Y directions.
        let mut scan = sack_room().with_ground(&crate::dock::fixture([2., 1.45, -FRAC_PI_2])).unwrap();
        if mesh {
            scan = with_mesh(scan, &crate::scene::mesh::tests::square(4., 0.), &[], &[]);
        }
        assert!(scan.can_place([0.218, 0., 0.], 0.1765));
        assert!(!scan.can_place([0.25, 0., 0.], 0.1765));
        let mut w = Worker::new();
        w.handle(Request::LoadLidar(Box::new(scan)));
        let scan = w.lidar.as_ref().unwrap();
        let face = scan.ahead().end[1];
        assert!((face - 1.398).abs() < 1e-8, "wrong dock face {face}");
        // The spring plate top is a traversable surface for the caster.
        let down = w.dynamics.floor_ray([0.354, 0., 0.05], [0., 0., -1.], 0.1).unwrap();
        assert!((down - 0.049).abs() < 1e-8, "plate at {}", 0.05 - down);
        let events = steps(&mut w, &mut 0, 1200, [0.4; 2]);
        let samples: Vec<_> = events.iter().filter_map(|e| match e.signal {
            Signal::Dock { seated, .. } => Some((e.tick, seated)),
            _ => None,
        }).collect();
        assert_eq!(samples.first(), Some(&(0, false)));
        assert_eq!(samples.len(), 1200);
        assert!(samples.iter().enumerate().all(|(i, s)| s.0 == SPAN * i as u64));
        assert!(samples.iter().any(|s| s.1), "failed to seat at {:?}", w.body());
        assert!(events.iter().any(|e| matches!(e.signal, Signal::Bumper { closed: true, .. })));
        assert!((0.21..0.24).contains(&w.body().pose[0]));
        w.handle(Request::LoadLidar(Box::new(sack_room())));
        assert!(w.lidar.as_ref().unwrap().ahead().end[1] > 3.9);
        assert!(w.dynamics.obstacle_distance([0.42, 0., 0.05]) > 0.5);
    }
}

#[test]
fn beacon_visibility_uses_the_pose_at_the_transmitted_bit() {
    let scan = lidar::Lidar::new(60, 60, 0.05, &room(60, 60), [1.6, 1.5, PI], 0, [0.; 3])
        .unwrap()
        .with_ground(&crate::dock::fixture([1., 1.5, 0.]))
        .unwrap();
    let mut w = Worker::new();
    w.handle(Request::LoadLidar(Box::new(scan)));
    let path = Path {
        start: SPAN,
        from: Body::default(),
        to: Body {
            pose: [0., 0.14, 0.],
            ..Body::default()
        },
    };
    let masks_at = |t| match w.dock_input(t, &path.at(t)).unwrap() {
        Signal::Dock { masks, .. } => masks,
        _ => unreachable!(),
    };
    let edge = 4 * crate::MS;
    let masks = masks_at(edge);
    assert_ne!(masks, masks_at(SPAN));
    assert_ne!(masks, masks_at(2 * SPAN));
    let mut events = Vec::new();
    w.dock_pulses(path, SPAN, &mut events);
    assert_eq!(
        events,
        [Event {
            tick: edge,
            signal: Signal::DockIr { masks }
        }]
    );
    let emitted = steps(&mut w, &mut 0, 16, [0.; 2]);
    let inside: Vec<_> = emitted
        .iter()
        .filter_map(|e| matches!(e.signal, Signal::DockIr { .. }).then_some(e.tick))
        .collect();
    // 0 and 20 ms fall exactly on physics boundaries. No ninth bit.
    assert_eq!(inside, [4, 8, 12, 16, 24, 28].map(|ms| ms * crate::MS));
}

#[test]
fn dock_contact_is_present_before_the_first_span_and_on_restart() {
    let scan = sack_room().with_ground(&crate::dock::fixture([2., 1.232, -FRAC_PI_2])).unwrap();
    let mut w = Worker::new();
    w.handle(Request::LoadLidar(Box::new(scan)));
    for keep in [None, Some(true), Some(false)] {
        if let Some(keep) = keep {
            w.handle(Request::Reset { keep, edge: None });
        }
        let events = w.contact_update(0);
        assert!(events.iter().any(|e| matches!(e.signal, Signal::Dock { seated: true, .. })));
    }
    let events = steps(&mut w, &mut 0, 400, [0.; 2]);
    assert_eq!(events.iter().filter(|e| matches!(e.signal, Signal::Dock { seated: true, .. })).count(), 400);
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
fn the_true_state_is_published_at_every_step_and_changes_nothing() {
    let slot: &'static true_pose::Slot = Box::leak(Box::new(true_pose::Slot::new()));
    let newest: &'static std::sync::atomic::AtomicU32 = Box::leak(Box::new(Default::default()));
    let run = |publish: bool| {
        let mut w = in_room([1.0, 1.0, 0.0]);
        if publish {
            w.truth = true_pose::Writer::begin_in(slot, newest);
        }
        w.handle(Request::SetTable { at: 0, table: lidar::Table { driven: true, rpm: 300.0 } });
        let (mut now, mut seen, mut heads) = (0, Vec::new(), Vec::new());
        for _ in 0..80 {
            w.step(now, [0.3, 0.3]);
            if let Some(t) = slot.read().filter(|_| publish) {
                // The optical plane is where the model puts the scanner.
                assert!((t.scanner_z - 0.088).abs() < 0.01 && t.floor_z == 0.0, "{} {}", t.scanner_z, t.floor_z);
                seen.push((t.sequence, t.ticks, t.pose, t.flags));
                heads.push(t.head);
            }
            now += SPAN;
        }
        let Reply::Snapshot(snap) = w.handle(Request::LidarFlushSnapshot(now)) else { panic!() };
        (seen, heads, format!("{:?} {:?}", snap.pose, snap.lidar_json.len()))
    };
    let (seen, heads, with) = run(true);
    let (_, _, without) = run(false);
    assert_eq!(with, without, "publishing changed the simulation");
    assert_eq!(seen.len(), 80);
    for (i, (sequence, ticks, pose, flags)) in seen.iter().enumerate() {
        assert_eq!((*sequence, *ticks), (i as u64 + 1, i as u64 * SPAN));
        assert_eq!(flags & 3, 3, "scanner present and turning");
        if i > 0 {
            assert!(pose[0] >= seen[i - 1].2[0], "driving forward");
        }
    }
    assert!(seen[79].2[0] > seen[0].2[0] + 0.01 && seen[0].2[0] > 0.9, "scene coordinates: {:?}", seen[0].2);
    // 300 rpm: 1.8 degrees per millisecond, 4.5 degrees per step.
    let turned = |a: f64, b: f64| (b - a).rem_euclid(std::f64::consts::TAU);
    for pair in heads.windows(2) {
        let d = turned(pair[0], pair[1]);
        let d = d.min(std::f64::consts::TAU - d);
        assert!((d - 4.5_f64.to_radians()).abs() < 0.02, "head step {d}");
    }
}

fn start_viewer(w: &mut Worker, h: &'static history::History, bench: bool) {
    static SKINS: crate::observe::soft_skin::Slot = crate::observe::soft_skin::Slot::new();
    let slot = Box::leak(Box::new(true_pose::Slot::new()));
    let newest = Box::leak(Box::new(Default::default()));
    w.truth = true_pose::Writer::begin_in(slot, newest);
    let inspector = (!bench).then(|| &*Box::leak(Box::new(latest_io::Slot::new())));
    w.viewer = Some(Viewer::new(h, &SKINS, w.truth.identity().0, inspector));
}

#[test]
fn robot_live_counts_measured_bearings_across_drain_stop_and_restart() {
    static H: history::History = history::History::new();
    let mut w = in_room([1., 1., 0.]);
    start_viewer(&mut w, &H, false);
    let mut rays = 0;
    for k in 0..=86 {
        let now = k * SPAN;
        if k == 81 || k == 83 {
            let rpm = if k == 81 { 0. } else { 300. };
            w.handle(Request::SetTable { at: now, table: lidar::Table { driven: rpm > 0., rpm } });
            w.handle(Request::LidarClearDelta);
            rays = 0;
        }
        let Reply::Step(step) = w.handle(Request::Step { supply_v: None, now, duty: [0.; 2], illuminated: false }) else { panic!() };
        let row = step.live.unwrap();
        let Reply::Observation { rays: delta, .. } = w.handle(Request::Observe(now)) else { panic!() };
        rays += delta.len() as u64;
        assert_eq!(row.rays, rays.min(360));
        assert_eq!(row.flags & true_pose::FLAG_SPINNING != 0, !(81..83).contains(&k));
        if k == 80 {
            assert_eq!(row.rays, 360);
        }
        if k == 84 {
            assert!((4..=5).contains(&row.rays));
        }
    }
}

#[test]
fn robot_live_tracks_native_inputs_and_does_not_change_tick_replies() {
    static H: history::History = history::History::new();
    let mut quiet = in_room([1.0, 1.0, 0.3]);
    let mut viewed = in_room([1.0, 1.0, 0.3]);
    start_viewer(&mut viewed, &H, false);
    let slot = viewed.viewer.as_ref().unwrap().inspector.unwrap();
    assert_eq!(slot.read(), None);
    let mut sequence = 0;
    // The native controller requests samples every ms, with a separate
    // unsampled step at each intermediate half-ms physics boundary.
    for ms in 0..=50 {
        let end = ms * crate::MS;
        let duty = if ms == 0 { [0.; 2] } else { [-0.3, 0.45] };
        if ms % 5 == 3 {
            let at = end - crate::MS / 2;
            let before = slot.read();
            assert_eq!(
                tick_state(&quiet.tick(at, duty, true, false)),
                tick_state(&viewed.tick(at, duty, true, false)),
            );
            assert_eq!(slot.read(), before, "intermediate step leaked as an MCU sample");
        }
        let expected = quiet.tick(end, duty, true, true);
        let actual = viewed.tick(end, duty, true, true);
        assert_eq!(tick_state(&actual), tick_state(&expected));
        let row = slot.read().unwrap();
        if ms % 5 == 0 || ms % 5 == 3 {
            sequence += 1;
            assert_eq!(row.ticks, end);
            assert_eq!(row.pose, actual.scene_pose.unwrap());
            assert_eq!(row.pulses, actual.pulses);
            assert_eq!(row.rim, actual.wheels);
            assert_eq!(row.duty, duty);
            assert_eq!((row.bumper, row.cliff), (actual.bumper.into(), actual.cliff.into()));
            assert_eq!((row.raw_gyro, row.raw_accel), actual.imu.unwrap().0);
            assert_eq!(row.imu_hz, 1000);
            assert_eq!(row.flags, 0xf00 | latest_io::SIL | latest_io::IMU_VALID | true_pose::FLAG_HEAD | true_pose::FLAG_SPINNING);
            assert!((row.rpm - 300.).abs() < 1e-9);
        }
        assert_eq!((row.sequence, row.epoch), (sequence, 0));
    }
    viewed.handle(Request::Reset { keep: false, edge: None });
    viewed.tick(0, [0.; 2], true, true);
    let last = slot.read().unwrap();
    assert_eq!((last.sequence, last.epoch, last.ticks), (sequence + 1, 1, 0));

    // An independent desktop bench never supplies an inspector row.
    static BENCH: history::History = history::History::new();
    start_viewer(&mut quiet, &BENCH, true);
    let Reply::Step(step) = quiet.handle(Request::Step {
        supply_v: None,
        now: 21 * SPAN, duty: [0.; 2], illuminated: true,
    }) else { panic!() };
    assert_eq!(step.live, None);
    assert_eq!(slot.read(), Some(last));
}

#[test]
fn hammering_the_soft_view_leaves_identical_worker_state_bytes() {
    use crate::observe::soft_skin::{Slot, STRIDE};
    use std::{io::Write, sync::atomic::AtomicU32};
    // Private slots keep other simultaneous suite workers from retiring
    // this writer. Both runs publish, only the second has a reader.
    static HISTORY: history::History = history::History::new();
    static TRUTH: true_pose::Slot = true_pose::Slot::new();
    static NEWEST: AtomicU32 = AtomicU32::new(0);
    static SKINS: Slot = Slot::new();
    let trial = |busy: bool| {
        thread::scope(|scope| {
            let mut w = Worker::new();
            w.truth = true_pose::Writer::begin_in(&TRUTH, &NEWEST);
            let (run, epoch) = w.truth.identity();
            static LIVE: latest_io::Slot = latest_io::Slot::new();
            w.viewer = Some(Viewer::new(&HISTORY, &SKINS, run, Some(&LIVE)));
            w.handle(Request::LoadLidar(Box::new(room_with_sack())));
            w.handle(Request::SetTable {
                at: 0,
                table: lidar::Table {
                    driven: true,
                    rpm: 300.0,
                },
            });
            let faces = w.lidar.as_ref().unwrap().skins[0].faces.len();
            let (hold, done) = mpsc::channel::<()>();
            let reader = busy.then(|| {
                let (ready, wait) = mpsc::sync_channel(0);
                let reader = scope.spawn(move || {
                    let mut out = vec![0.; STRIDE * faces];
                    assert_eq!(SKINS.read(run, epoch, &mut out), faces as i32);
                    let initial = out.clone();
                    ready.send(()).unwrap();
                    let mut copies = 0;
                    while let Err(mpsc::TryRecvError::Empty) = done.try_recv() {
                        if SKINS.read(run, epoch, &mut out) == faces as i32 {
                            copies += 1;
                        }
                    }
                    assert_eq!(SKINS.read(run, epoch, &mut out), faces as i32);
                    assert!(out != initial, "the reader never received a changed skin");
                    copies
                });
                wait.recv().unwrap();
                reader
            });
            let mut bytes = Vec::new();
            let mut pressed = false;
            for step in 0..600 {
                let tick = w.tick(step * SPAN, [0.65; 2], true, true);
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

#[test]
fn physics_history_follows_the_actual_joints_and_springs_of_each_model() {
    for (index, id) in robot::builtin_model_ids().iter().enumerate() {
        let selected = robot::resolve_value(id).unwrap();
        let model = &selected.robot.model;
        let mut w = Worker::with_model(model);
        let code = robot::model_id(&model.name);
        // Separate static storage for each private worker in this test.
        static RINGS: [history::History; sweepersim_robots::ROBOTS.len()] =
            [const { history::History::new() }; sweepersim_robots::ROBOTS.len()];
        let h = &RINGS[index];
        start_viewer(&mut w, h, true);
        let mut previous = None;
        let mut moved = false;
        for k in 0..80 {
            let s = *w.dynamics.state();
            let roller = w.dynamics.roller_angle().unwrap();
            let turn = w.body().rotation();
            w.step(k * SPAN, [0.2, 0.6]);
            let result = h.read(1, k, 1, |_, t| {
                // The model code is a stable identity, not a list position.
                assert_eq!((t.abi, t.size, t.model), (1, 232, code));
                assert_eq!((t.sequence, t.ticks, t.epoch), (k + 1, k * SPAN, 0));
                assert_eq!((t.roll, t.pitch), (s.attitude[0], s.attitude[1]));
                assert_eq!(t.flags & 3, 0, "no scanner attached");
                assert_ne!(t.flags & history::BENCH, 0);
                assert_eq!(t.flags & 16 != 0, s.lds_cap.is_some());
                assert_ne!(t.flags & 32, 0);
                assert_eq!((t.bumper, t.cap), (s.bumper, s.lds_cap.unwrap_or_default()));
                assert_eq!((t.swivel, t.roller), (s.swivel, roller));
                assert_eq!(t.suspension, s.suspension);
                for (i, name) in ["suspension_left", "suspension_right"].iter().enumerate() {
                    let j = model.joints.iter().find(|j| j.name == *name).unwrap();
                    assert_eq!(t.compression[i], s.suspension[i] - j.spring_reference);
                    assert_eq!(t.angle[i], s.wheels[i].angle);
                    assert_eq!(t.speed[i], s.wheels[i].speed);
                    assert_eq!(t.rim[i], s.wheels[i].speed * w.fit.wheel[i]);
                    assert_eq!(t.load[i], s.wheels[i].load);
                    assert_eq!(t.flags & (4 << i) != 0, s.wheels[i].slipping);
                }
                assert_eq!(t.yaw_rate, unapply(&turn, s.angular_velocity)[2]);
                let force = apply(&turn, t.accel);
                let before: [f64; 3] = previous.unwrap_or(s.velocity);
                for i in 0..3 {
                    let g = if i == 2 { imu::GRAVITY } else { 0.0 };
                    assert!((force[i] - g - (s.velocity[i] - before[i]) * 400.0).abs() < 1e-10);
                }
                moved |= t.angle[1] > t.angle[0] && t.roller.abs() > 0.01;
            });
            assert_eq!(result, (1, 0));
            previous = Some(s.velocity);
        }
        assert!(moved, "{id} did not turn the wheels");
    }
}

#[test]
fn physics_history_hammering_the_reader_changes_no_worker_reply() {
    use std::sync::atomic::{AtomicBool, Ordering};
    static H: history::History = history::History::new();
    let run = |viewed| {
        let mut w = in_room([1.0, 1.0, 0.0]);
        if viewed {
            start_viewer(&mut w, &H, false);
        }
        w.handle(Request::SetTable { at: 0, table: lidar::Table { driven: true, rpm: 300.0 } });
        let mut replies = Vec::new();
        for k in 0..160 {
            let now = k * SPAN;
            let tick = w.tick(now, [0.25, 0.52], true, true);
            replies.push(format!("{tick:?}"));
        }
        let Reply::Snapshot(s) = w.handle(Request::LidarFlushSnapshot(160 * SPAN)) else { panic!() };
        replies.push(format!("{s:?}"));
        w.handle(Request::Reset { keep: false, edge: None });
        replies.push(format!("{:?}", w.tick(160 * SPAN, [0.0; 2], true, true)));
        replies
    };
    let without = run(false);
    let done = AtomicBool::new(false);
    let with = thread::scope(|scope| {
        let reader = scope.spawn(|| {
            let mut count = 0;
            loop {
                count += H.read(0, u64::MAX, 1, |_, t| {
                    assert_eq!(t.ticks, (t.sequence - 1) * SPAN);
                }).0;
                if done.load(Ordering::Acquire) {
                    return count;
                }
            }
        });
        let with = run(true);
        done.store(true, Ordering::Release);
        assert!(reader.join().unwrap() > 0);
        with
    });
    assert_eq!(with, without);
    let result = H.read(0, 0, 200, |i, t| {
        assert_eq!(t.sequence, i as u64 + 1);
        assert_eq!(t.epoch, u32::from(i == 160));
        assert_eq!(t.flags & history::BENCH, 0);
        assert_eq!(t.flags & 3, 3);
        assert!((t.rpm - 300.0).abs() < 1e-9);
        if i == 0 || i == 160 {
            let norm = t.accel.iter().map(|x| x * x).sum::<f64>().sqrt();
            assert!((norm - imu::GRAVITY).abs() < 1e-10);
        }
    });
    assert_eq!(result, (161, 0));
}

#[test]
fn rocking_inside_a_gap_never_generates_a_count_and_reversal_retraces_the_edge() {
    let mut events = Vec::new();
    for i in 0..100 {
        let at = if i % 2 == 0 { 0.24 } else { -0.24 };
        assert_eq!(encoder_slots(0, i * SPAN, at, -at, &mut events), 0);
    }
    assert!(events.is_empty());
    assert_eq!(encoder_slots(0, 0, 0., 0.5, &mut events), 1);
    assert_eq!(encoder_slots(0, SPAN, 0.5, 0., &mut events), 0);
    assert_eq!(encoder_slots(0, 2 * SPAN, 0., -0.5, &mut events), 1);
    for (i, event) in events.iter().enumerate() {
        assert_eq!(event.tick, (i as u64) * SPAN + SPAN / 2);
        assert_eq!(event.signal, Signal::Encoder { wheel: 0, high: i != 1 });
    }
}

#[test]
fn powered_encoder_counts_follow_each_rotor_even_when_the_body_cannot_translate() {
    let mut w = Worker::new();
    w.handle(Request::NoTraction);
    w.handle(Request::BlockWheel { side: 1, blocked: true });
    let start = w.dynamics.state().wheels;
    let mut rises = [0; 2];
    for i in 0..400 {
        let (events, _) = w.integrate(i * SPAN, [1.; 2], Some(15.6));
        for e in events {
            if let Signal::Encoder { wheel, high: true } = e.signal {
                rises[wheel] += 1;
            }
        }
    }
    let state = w.dynamics.state();
    assert!(state.wheels[0].slipping && state.wheels[0].speed > 1.);
    assert!(state.axle[0].hypot(state.axle[1]) < 0.001);
    assert_eq!(rises[1], 0);
    assert_eq!(rises, w.pulses);
    for i in 0..2 {
        let pitches = (state.wheels[i].angle - start[i].angle) * w.fit.wheel[i] / w.fit.pitch[i];
        assert!((rises[i] as f64 - pitches).abs() < 1.);
    }
}

#[test]
fn encoder_edges_follow_the_wheel_in_both_directions() {
    let mut w = Worker::new();
    let (mut now, mut events) = (0, Vec::new());
    let mut travel = [0.0; 2];
    let mut angle = w.dynamics.state().wheels.map(|s| s.angle);
    let mut turned = [[false; 2]; 2];
    for (spans, duty) in [(400, [0.5, 0.3]), (400, [-0.5, -0.6]), (200, [0.0; 2])] {
        for _ in 0..spans {
            events.extend(steps(&mut w, &mut now, 1, duty));
            let next = w.dynamics.state().wheels.map(|s| s.angle);
            for i in 0..2 {
                travel[i] += (next[i] - angle[i]).abs() * w.fit.wheel[i];
                turned[i][usize::from(next[i] > angle[i])] = true;
            }
            angle = next;
        }
    }
    assert_eq!(turned, [[true; 2]; 2], "both wheels turn both ways");
    for i in 0..2 {
        let edges = channel(&events, |s| match *s {
            Signal::Encoder { wheel, high } if wheel == i => Some(high),
            _ => None,
        });
        // Rising and falling alternate, starting with a rising edge, at
        // strictly increasing ticks.
        assert!(edges.iter().enumerate().all(|(k, e)| e.1 == (k % 2 == 0)));
        assert!(edges.windows(2).all(|p| p[0].0 < p[1].0));
        let rising = edges.iter().filter(|e| e.1).count() as u64;
        let falling = edges.len() as u64 - rising;
        assert!(rising - falling <= 1);
        let expected = travel[i] / w.fit.pitch[i];
        println!("wheel {i}: {rising} pulses for {:.4} m, {expected:.3} pitches", travel[i]);
        assert!((rising as f64 - expected).abs() < 1.0, "{rising} vs {expected}");
        assert_eq!(rising, w.pulses[i]);
    }
}

#[test]
fn observe_transfers_only_new_rays_in_scene_coordinates() {
    let mut worker = Worker::new();
    let start = [0.5, 0.5, 0.0];
    let scan = lidar::Lidar::new(1, 1, 1.0, ".", start, 0, [0.0; 3]).unwrap();
    worker.handle(Request::LoadLidar(Box::new(scan)));
    let Reply::Observation { pose, rays, .. } = worker.handle(Request::Observe(80_000)) else {
        panic!("expected observation");
    };
    let pose = pose.unwrap();
    assert!(pose.iter().zip(start).all(|(a, b)| (a - b).abs() < 1e-9), "{pose:?}");
    assert_eq!(rays.len(), 2);
    assert_eq!((rays[0].tick, rays[0].bin), (40_000, 0));
    assert_eq!((rays[1].tick, rays[1].bin), (80_000, 1));
    // The turntable 31 mm ahead of the axle; the settled chassis leans
    // forward by a few hundredths of a degree and rolls by less.
    let [x, y] = rays[0].origin;
    assert!((x - 0.531).abs() < 1e-4 && (y - 0.5).abs() < 1e-6, "{:?}", rays[0].origin);
    let Reply::Observation { rays, .. } = worker.handle(Request::Observe(80_000)) else {
        panic!("expected observation");
    };
    assert!(rays.is_empty());
    let Reply::Observation { rays, .. } = worker.handle(Request::Observe(120_000)) else {
        panic!("expected observation");
    };
    assert_eq!(rays.len(), 1);
    assert_eq!((rays[0].tick, rays[0].bin), (120_000, 2));
}

#[test]
fn the_table_sets_the_pace_of_the_next_observation() {
    let mut worker = Worker::new();
    let table = |rpm| lidar::Table { driven: true, rpm };
    // Without a scene the request is harmless.
    worker.handle(Request::SetTable { at: 0, table: table(300.0) });
    let scan = lidar::Lidar::new(1, 1, 1.0, ".", [0.5, 0.5, 0.0], 0, [0.0; 3]).unwrap();
    worker.handle(Request::LoadLidar(Box::new(scan)));
    let ticks = |worker: &mut Worker, to| {
        let Reply::Observation { rays, .. } = worker.handle(Request::Observe(to)) else { panic!() };
        rays.iter().map(|r| (r.tick, r.bin)).collect::<Vec<_>>()
    };
    worker.handle(Request::SetTable { at: 0, table: table(0.0) });
    assert!(ticks(&mut worker, 400_000).is_empty());
    // The speed counts from `at`, and what came before is flushed at
    // the old one.
    worker.handle(Request::SetTable { at: 400_000, table: table(150.0) });
    assert_eq!(ticks(&mut worker, 640_000), [(480_000, 0), (560_000, 1), (640_000, 2)]);
    // 0.75 of a bin was turned since the sample at 640,000: a quarter
    // is left, which takes 10,000 ticks at 300 rpm.
    worker.handle(Request::SetTable { at: 700_000, table: table(300.0) });
    assert_eq!(ticks(&mut worker, 800_000), [(710_000, 3), (750_000, 4), (790_000, 5)]);
}

#[test]
fn observations_inside_a_span_see_only_what_is_due() {
    let start = [2.0, 2.0, 0.3];
    let (mut a, mut b) = (in_room(start), in_room(start));
    let (mut rays_a, mut rays_b) = (Vec::new(), Vec::new());
    let duty = [0.5, 0.4];
    for k in 0..240u64 {
        let now = k * SPAN;
        a.handle(Request::Step { supply_v: None, now, duty, illuminated: true });
        b.handle(Request::Step { supply_v: None, now, duty, illuminated: true });
        if k < 40 {
            continue;
        }
        // b looks at an odd instant inside every span.
        let mid = now + 1 + (k * 37_003) % (SPAN - 1);
        let Reply::Observation { pose, rays, .. } = b.handle(Request::Observe(mid)) else {
            panic!("expected an observation")
        };
        assert!(rays.iter().all(|r| r.tick <= mid), "{rays:?} after {mid}");
        // The axle at that instant, between the ends of the span.
        let path = b.path();
        let [u, v, turn] = path.at(mid).pose;
        let (sin, cos) = start[2].sin_cos();
        let want = [start[0] + cos * u - sin * v, start[1] + sin * u + cos * v, start[2] + turn];
        assert_eq!(pose, Some(want));
        assert!(path.from.pose != path.to.pose && path.at(mid).pose != path.to.pose);
        rays_b.extend(rays);
        if k % 10 == 0 {
            let Reply::Observation { rays, .. } = a.handle(Request::Observe(now + SPAN)) else {
                panic!("expected an observation")
            };
            rays_a.extend(rays);
        }
    }
    let end = 240 * SPAN;
    for (w, rays) in [(&mut a, &mut rays_a), (&mut b, &mut rays_b)] {
        if let Reply::Observation { rays: rest, .. } = w.handle(Request::Observe(end)) {
            rays.extend(rest);
        }
    }
    // Where the scanner was asked from does not change any ray.
    let skip = rays_a.iter().position(|r| r.tick > 40 * SPAN).unwrap();
    let first = rays_b.iter().position(|r| r.tick > 40 * SPAN).unwrap();
    assert!(rays_a.len() - skip > 800);
    assert_eq!(rays_a[skip..], rays_b[first..]);
}

/// IMU samples every fourth span, as DRDY does.
fn imu_run(duty: [f64; 2], spans: u64) -> (Worker, Vec<(([i16; 3], [i16; 3]), [f64; 3], [f64; 3])>) {
    let mut w = Worker::new();
    let mut samples = Vec::new();
    for k in 0..spans {
        w.step(k * SPAN, duty);
        if k % 4 == 1 {
            let Reply::Imu { raw, accel, gyro } = w.handle(Request::Imu) else { panic!() };
            samples.push((raw, accel, gyro));
        }
    }
    (w, samples)
}

#[test]
fn imu_at_rest_reads_gravity_alone() {
    let (w, samples) = imu_run([0.0; 2], 200);
    let body = w.path().at(w.clock);
    let up = unapply(&body.rotation(), [0.0, 0.0, imu::GRAVITY]);
    let level = imu::bosch_raw(up, [0.0; 3]);
    println!(
        "at rest: pitch {:.4}° roll {:.4}°, raw {:?}, level would read {:?}",
        body.pitch / DEG,
        body.roll / DEG,
        samples.last().unwrap().0,
        imu::bosch_raw([0.0, 0.0, imu::GRAVITY], [0.0; 3])
    );
    for (raw, accel, _) in &samples[2..] {
        assert_eq!(raw.0, [0; 3]);
        for i in 0..3 {
            assert!((raw.1[i] - level.1[i]).abs() <= 1, "{raw:?} vs {level:?}");
        }
        let norm = accel.iter().map(|a| a * a).sum::<f64>().sqrt();
        assert!((norm - imu::GRAVITY).abs() < imu::GRAVITY / 16_384.0, "{norm}");
    }
    // The robot settles nearly level on its suspension and castor.
    assert!(body.pitch.abs() < 0.1 * DEG && body.roll.abs() < 0.01 * DEG);
}

#[test]
fn imu_in_a_pivot_sees_the_centripetal_acceleration() {
    let (w, samples) = imu_run([-0.4, 0.4], 1200);
    let body = w.path().at(w.clock);
    let up = unapply(&body.rotation(), [0.0, 0.0, imu::GRAVITY]);
    let (_, accel, gyro) = *samples.last().unwrap();
    let rate = gyro[2];
    let expected = -rate * rate * 0.11;
    let kinematic = [accel[0] - up[0], accel[1] - up[1]];
    println!(
        "pivot at {rate:.4} rad/s: x {:.4} m/s² (−w²·0.11 = {expected:.4}), y {:.4} m/s², gyro {gyro:?}",
        kinematic[0], kinematic[1]
    );
    assert!(rate > 0.9);
    assert!((kinematic[0] - expected).abs() < 0.05 * expected.abs(), "{kinematic:?}");
    assert!(kinematic[1].abs() < 0.05 * expected.abs(), "{kinematic:?}");
    assert!(gyro[0].abs() < 0.01 && gyro[1].abs() < 0.01);
}

/// A 3 m × 2.5 m room with a pillar, a pocket of unknown space, a
/// diagonal run of single wall cells and an L-shaped wall.
fn cluttered() -> (usize, usize, f64, Vec<u8>) {
    let (w, h) = (60usize, 50usize);
    let mut g = vec![b'.'; w * h];
    for j in 0..h {
        for i in 0..w {
            let wall = i == 0 || j == 0 || i == w - 1 || j == h - 1
                || (20..23).contains(&i) && (10..14).contains(&j)
                || (i >= 30 && i < 38 && j == i - 25)
                || i == 8 && (30..44).contains(&j)
                || (8..18).contains(&i) && j == 30;
            if wall {
                g[j * w + i] = b'#';
            } else if (40..48).contains(&i) && (30..40).contains(&j) {
                g[j * w + i] = b'?';
            }
        }
    }
    (w, h, 0.05, g)
}

/// Whether a cell blocks the robot: a wall or unknown cell, or the
/// one-cell frame that `scene::build` puts round the plan.
fn cell_blocks(w: usize, h: usize, g: &[u8], i: isize, j: isize) -> bool {
    let (wi, hi) = (w as isize, h as isize);
    if i < -1 || j < -1 || i > wi || j > hi {
        return false;
    }
    if i == -1 || j == -1 || i == wi || j == hi {
        return true;
    }
    matches!(g[j as usize * w + i as usize], b'#' | b'?')
}

/// Distance from a map point to the nearest blocking cell.
fn grid_distance(plan: &(usize, usize, f64, Vec<u8>), [x, y]: [f64; 2]) -> f64 {
    let (w, h, cell, g) = plan;
    let mut best = f64::INFINITY;
    for j in -1..=*h as isize {
        for i in -1..=*w as isize {
            if cell_blocks(*w, *h, g, i, j) {
                let (x0, y0) = (i as f64 * cell, j as f64 * cell);
                let dx = (x0 - x).max(x - x0 - cell).max(0.0);
                let dy = (y0 - y).max(y - y0 - cell).max(0.0);
                best = best.min(dx.hypot(dy));
            }
        }
    }
    best
}

/// How deep a map point lies inside the blocking cells: its distance
/// to the nearest free cell, zero outside them.
fn grid_depth(plan: &(usize, usize, f64, Vec<u8>), [x, y]: [f64; 2]) -> f64 {
    let (w, h, cell, g) = plan;
    let (ci, cj) = ((x / cell).floor() as isize, (y / cell).floor() as isize);
    if !cell_blocks(*w, *h, g, ci, cj) {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for j in cj - 4..=cj + 4 {
        for i in ci - 4..=ci + 4 {
            let inside = i >= 0 && j >= 0 && i < *w as isize && j < *h as isize;
            if inside && !cell_blocks(*w, *h, g, i, j) {
                let (x0, y0) = (i as f64 * cell, j as f64 * cell);
                let dx = (x0 - x).max(x - x0 - cell).max(0.0);
                let dy = (y0 - y).max(y - y0 - cell).max(0.0);
                best = best.min(dx.hypot(dy));
            }
        }
    }
    best
}

#[test]
fn the_solvers_walls_lie_on_the_cells_the_lidar_reads() {
    // The scene is attached after the robot has driven on the empty
    // plane, so the map transform turns and shifts the world, as
    // bench/closed_loop computes it.
    let plan = cluttered();
    let (pw, ph, cell, grid) = plan.clone();
    let mut w = Worker::new();
    let mut now = 0;
    steps(&mut w, &mut now, 300, [0.5, 0.3]);
    let pose = w.body().pose;
    let at = [1.0, 1.25, 0.7];
    let yaw = at[2] - pose[2];
    let (sin, cos) = yaw.sin_cos();
    let transform = [
        at[0] - cos * pose[0] + sin * pose[1],
        at[1] - sin * pose[0] - cos * pose[1],
        yaw,
    ];
    let text = String::from_utf8(grid.clone()).unwrap();
    let scan = lidar::Lidar::new(pw, ph, cell, &text, transform, now, pose)
        .unwrap()
        .with_sensor(robot::active().scanner());
    w.handle(Request::LoadLidar(Box::new(scan)));
    let world = |[x, y]: [f64; 2]| {
        let (dx, dy) = (x - transform[0], y - transform[1]);
        [cos * dx + sin * dy, -sin * dx + cos * dy]
    };

    // Everywhere over the plan, the distance to the solver's boxes is
    // the distance to the blocking cells: the boxes are the cells.
    let mut rng = 0x2545_F491_4F6C_DD1D_u64;
    let mut unit = move || {
        rng ^= rng >> 12;
        rng ^= rng << 25;
        rng ^= rng >> 27;
        (rng.wrapping_mul(0x2545F4914F6CDD1D) >> 11) as f64 / (1u64 << 53) as f64
    };
    let mut inside = 0;
    for _ in 0..4000 {
        let m = [unit() * (pw + 2) as f64 * cell - cell, unit() * (ph + 2) as f64 * cell - cell];
        let [x, y] = world(m);
        let solver = w.dynamics.obstacle_distance([x, y, 0.1]);
        let want = grid_distance(&plan, m);
        inside += usize::from(want == 0.0);
        assert!((solver - want).abs() < 1e-9, "at map {m:?}: solver {solver}, grid {want}");
    }
    assert!(inside > 400, "{inside}");

    // Driven round the room, into its walls and the clutter: the pose
    // reported in scene coordinates stands where the dynamics has the
    // robot against the boxes, and the shell's outline, its front arc
    // where the bumper has it, stays out of the blocking cells.
    let mut schedule = Vec::new();
    for _ in 0..24 {
        schedule.push([unit() * 1.2 - 0.6, unit() * 1.2 - 0.6]);
        schedule.push([0.5, 0.5]);
    }
    let (mut worst, mut deepest, mut touching) = (0.0_f64, 0.0_f64, 0);
    for duty in schedule {
        for _ in 0..160 {
            steps(&mut w, &mut now, 1, duty);
            let Reply::Observation { pose: Some([x, y, heading]), z_roll_pitch: Some([_, roll, pitch]), .. } =
                w.handle(Request::Observe(now))
            else {
                panic!("expected an observation with a pose")
            };
            let s = w.dynamics.state();
            let solver = w.dynamics.obstacle_distance([s.axle[0], s.axle[1], 0.1]);
            worst = worst.max((solver - grid_distance(&plan, [x, y])).abs());
            touching += usize::from(s.touching);
            // The shell's rims, 14 and 78 mm above the floor, carried by
            // the chassis' roll and pitch: pushing into a wall pitches
            // the nose up by about half a degree, which moves the top
            // rim back by some 0.7 mm from above the axle's floor point.
            let turn = rotation(roll, pitch, heading);
            for k in 0..360 {
                let b = (k as f64).to_radians() - PI;
                // The front arc is the shell's circle moved back along
                // the bumper's joint.
                let q = if b.abs() <= FRAC_PI_2 { s.bumper } else { 0.0 };
                let r = q * b.cos() + (0.1765_f64.powi(2) - (q * b.sin()).powi(2)).sqrt();
                for z in [0.014, 0.078] {
                    let [u, v, _] = apply(&turn, [r * b.cos(), r * b.sin(), z]);
                    deepest = deepest.max(grid_depth(&plan, [x + u, y + v]));
                }
            }
        }
    }
    println!(
        "pose against the boxes off by {worst:.1e} m; touching in {touching} spans; \
         shell outline at most {:.3} mm inside the cells",
        deepest * 1e3
    );
    assert!(worst < 1e-6, "{worst}");
    assert!(touching > 200, "{touching}");
    assert!(deepest < 5e-4, "{deepest}");
}

fn head_on(yaw: f64) -> (Worker, Vec<Event>) {
    // The robot 0.2 m from the east wall's face at x = 3.95 m.
    let mut w = in_room([3.95 - 0.1765 - 0.2, 2.0, yaw]);
    let mut now = 0;
    let mut events = Vec::new();
    events.extend(steps(&mut w, &mut now, 1200, [0.4; 2]));
    (w, events)
}

#[test]
fn bumper_switches_close_on_the_side_of_the_contact() {
    for (yaw, expected) in [(0.0, [true, true]), (0.45, [false, true]), (-0.45, [true, false])] {
        let (w, events) = head_on(yaw);
        let mut closed = [false; 2];
        for side in 0..2 {
            let changes = channel(&events, |s| match *s {
                Signal::Bumper { side: k, closed } if k == side => Some(closed),
                _ => None,
            });
            closed[side] = changes.last().is_some_and(|c| c.1);
        }
        let snap = w.snapshot();
        println!(
            "heading {:5.1}°: switches {closed:?}, shell {:?} mm, contact {}",
            yaw / DEG,
            snap.compression,
            snap.contact
        );
        assert_eq!(closed, expected);
        assert_eq!(snap.bumper, u8::from(expected[0]) | u8::from(expected[1]) << 1);
        assert!(snap.contact);
        for side in 0..2 {
            assert_eq!(snap.compression[side] >= 4.5, expected[side], "{:?}", snap.compression);
        }
    }
}

#[test]
fn suspension_and_cap_recover_the_current_level_and_only_future_crossings() {
    let fit = Worker::new().fit;
    let before = Reading {
        suspension: [0., fit.wheel_drop[1] * 2.],
        cap: Some(0.),
        ..Default::default()
    };
    let after = Reading {
        suspension: [fit.wheel_drop[0] * 2., 0.],
        cap: Some(-fit.lds_cap.unwrap() * 2.),
        ..Default::default()
    };
    let edges = |reset_at| {
        let mut events = vec![];
        travel_events(&fit, 0, &before, &after, reset_at, &mut events);
        events.sort_by_key(|e| e.tick);
        events
    };
    let left = Signal::Drop {
        side: 0,
        lifted: true,
    };
    let right = |lifted| Signal::Drop { side: 1, lifted };
    let cap = Signal::Cap { pressed: true };
    let mid = SPAN / 2;
    let changes = [left, right(false), cap].map(|signal| Event { tick: mid, signal });
    assert_eq!(edges(None), changes);
    let mut expected = vec![Event {
        tick: mid - 1,
        signal: right(true),
    }];
    expected.extend(changes);
    assert_eq!(edges(Some(mid - 1)), expected);
    assert_eq!(edges(Some(mid)), changes);
    let tick = mid + 1;
    assert_eq!(edges(Some(tick)), [left, cap].map(|signal| Event { tick, signal }));
}

#[test]
fn suspended_wheels_report_from_actual_joint_travel_and_recover_on_the_floor() {
    for lifted in [[true, false], [false, true], [true; 2]] {
        let mut w = Worker::new();
        let mut now = 0;
        w.handle(Request::Lift(lifted));
        let events = steps(&mut w, &mut now, 400, [0.; 2]);
        w.flush(now);
        let snap = w.snapshot();
        let s = w.dynamics.state();
        assert_eq!(
            snap.wheel_drop, lifted,
            "joint positions {:?}",
            s.suspension
        );
        assert_eq!(snap.lds_cap, Some(false));
        for side in 0..2 {
            let rises = events
                .iter()
                .filter(|e| e.signal == Signal::Drop { side, lifted: true });
            assert_eq!(rises.count() > 0, lifted[side]);
            assert_eq!(s.suspension[side] <= w.fit.wheel_drop[side], lifted[side]);
        }
        if lifted == [true; 2] {
            assert_ne!(snap.cliff, 0);
        }
        w.handle(Request::Lift([false; 2]));
        let events = steps(&mut w, &mut now, 400, [0.; 2]);
        w.flush(now);
        assert_eq!(w.snapshot().wheel_drop, [false; 2]);
        for side in 0..2 {
            if lifted[side] {
                assert!(events.iter().any(|e| e.signal
                    == Signal::Drop {
                        side,
                        lifted: false
                    }));
            }
        }
    }
}

#[test]
fn physical_cap_crossing_reaches_the_snapshot_at_its_tick_and_survives_reset() {
    let mut w = Worker::new();
    let mut now = 0;
    w.handle(Request::PressCap(true));
    let press = Signal::Cap { pressed: true };
    let first = loop {
        let events = steps(&mut w, &mut now, 1, [0.; 2]);
        if let Some(e) = events.iter().find(|e| e.signal == press) {
            break e.tick;
        }
        assert!(now < 100 * crate::MS, "no compression: {:?}", w.reading.cap);
    };
    w.flush(first);
    assert_eq!(w.snapshot().lds_cap, Some(false));
    w.flush(first + 1);
    assert_eq!(w.snapshot().lds_cap, Some(true));
    steps(&mut w, &mut now, 160, [0.; 2]);
    w.handle(Request::Reset {
        keep: true,
        edge: None,
    });
    let edges = w.contact_update(now);
    assert!(edges.contains(&Event {
        tick: now,
        signal: press
    }));
    assert!(!w.contact_update(now).iter().any(|e| e.signal == press));
    w.handle(Request::PressCap(false));
    let release = steps(&mut w, &mut now, 200, [0.; 2]);
    assert!(release
        .iter()
        .any(|e| e.signal == Signal::Cap { pressed: false }));
    w.flush(now);
    assert_eq!(w.snapshot().lds_cap, Some(false));
}

#[test]
fn floor_sensors_and_the_stair_pit_follow_the_scene() {
    // The pit's edge 5 mm behind the front sensors, the castor clear.
    let mut w = in_room([1.0, 1.0, 0.0]);
    let edge = Some([1.15, 0.5, 1.15, 1.5]);
    let Reply::ContactUpdate(none) = w.handle(Request::ContactUpdate(5)) else { panic!() };
    // Only the wall-follow code, open floor all around, the board not yet told.
    assert_eq!(none, [Event { tick: 5, signal: Signal::Wall { code: 1023 } }]);
    w.handle(Request::SetEdge(edge));
    let Reply::ContactUpdate(gone) = w.handle(Request::ContactUpdate(7)) else { panic!() };
    let floor = |sensor, missing| Event { tick: 7, signal: Signal::Floor { sensor, missing } };
    assert_eq!(gone, [floor(0, true), floor(1, true)]);
    let Reply::ContactUpdate(again) = w.handle(Request::ContactUpdate(8)) else { panic!() };
    assert!(again.is_empty());
    // The robot stays on the floor, and the levels hold over a step.
    let mut now = 0;
    let events = steps(&mut w, &mut now, 40, [0.0; 2]);
    assert!(events.iter().all(|e| !matches!(e.signal, Signal::Floor { .. })), "{events:?}");
    assert_eq!(w.snapshot().cliff, 0b11);
    w.handle(Request::SetEdge(None));
    let Reply::ContactUpdate(back) = w.handle(Request::ContactUpdate(now)) else { panic!() };
    assert_eq!(back.len(), 2);
    // Applied at that tick: pending there, in the levels just after.
    assert_eq!(w.snapshot().pending, back);
    let Reply::Snapshot(snap) = w.handle(Request::LidarFlushSnapshot(now + 1)) else { panic!() };
    assert_eq!((snap.cliff, snap.pending.len()), (0, 0));
}

#[test]
fn floor_sensors_see_the_pit_before_the_wheels_reach_it() {
    let mut w = in_room([1.0, 1.0, 0.0]);
    let edge = [1.4, 0.5, 1.4, 1.5];
    w.handle(Request::SetEdge(Some(edge)));
    let mut now = 0;
    let mut seen = None;
    for _ in 0..2400 {
        let events = steps(&mut w, &mut now, 1, [0.4; 2]);
        if let Some(e) = events.iter().find(|e| matches!(e.signal, Signal::Floor { .. })) {
            seen = Some((e.tick, w.path().at(e.tick).pose[0]));
            break;
        }
    }
    let (tick, axle) = seen.expect("the front sensors reach the pit");
    // In map coordinates the axle starts at x = 1.0 m.
    let ahead = 1.4 - (1.0 + axle);
    println!("floor gone at tick {tick} with the axle {:.1} mm before the edge", ahead * 1e3);
    assert!((ahead - 0.155).abs() < 0.002, "{ahead}");
}

#[test]
fn a_restarted_board_is_told_every_input_again() {
    let (mut w, _) = head_on(0.0);
    let now = 1200 * SPAN;
    let events = w.step(now, [0.4; 2]);
    assert!(w.snapshot().bumper == 0b11);
    w.handle(Request::Reset { keep: true, edge: None });
    assert!(w.snapshot().pending.is_empty() && w.snapshot().bumper == 0);
    let Reply::ContactUpdate(again) = w.handle(Request::ContactUpdate(now + 5)) else { panic!() };
    let switch = |side| Event { tick: now + 5, signal: Signal::Bumper { side, closed: true } };
    let wall = Event { tick: now + 5, signal: Signal::Wall { code: 1023 } };
    assert_eq!(again, [switch(0), switch(1), wall], "{events:?}");
    // The robot did not move with the board, and the schedule goes on.
    let before = w.path().to;
    w.step(now + SPAN, [0.0; 2]);
    assert_eq!(w.path().from, before);
    // A fresh start puts the robot back at the origin, in the same room.
    w.handle(Request::Reset { keep: false, edge: None });
    assert!(w.span.is_none() && w.lidar.is_some());
    assert!(w.body().pose.iter().all(|v| v.abs() < 1e-9), "{:?}", w.body());
}

#[test]
fn the_same_requests_give_bit_identical_replies() {
    let run = || {
        let mut w = in_room([2.0, 2.0, 0.7]);
        let mut log = Vec::new();
        w.handle(Request::SetEdge(Some([3.0, 1.0, 3.0, 3.0])));
        for k in 0..800u64 {
            let now = k * SPAN;
            let duty = match k / 200 {
                0 => [0.6, 0.6],
                1 => [0.6, -0.3],
                2 => [-0.5, -0.4],
                _ => [1.0, 0.2],
            };
            let Reply::Step(s) = w.handle(Request::Step { supply_v: None, now, duty, illuminated: k % 7 != 0 }) else {
                panic!()
            };
            log.push(format!("{:?}", s.events));
            if k % 4 == 1 {
                if let Reply::Imu { raw, accel, gyro } = w.handle(Request::Imu) {
                    log.push(format!("{raw:?} {accel:?} {gyro:?}"));
                }
            }
            if let Reply::Observation { pose, z_roll_pitch, rays } =
                w.handle(Request::Observe(now + (k * 7919) % SPAN))
            {
                log.push(format!("{pose:?} {z_roll_pitch:?} {rays:?}"));
            }
            if k % 50 == 0 {
                if let Reply::Snapshot(snap) = w.handle(Request::LidarFlushSnapshot(now + SPAN - 1)) {
                    log.push(format!("{snap:?}"));
                }
            }
        }
        log
    };
    let (a, b) = (run(), run());
    let first = a.iter().zip(&b).position(|(x, y)| x != y);
    assert_eq!(first, None, "replies diverge at {first:?}");
    assert_eq!(a.len(), b.len());
}

// ── IMU rig: the worker driven the way the firmware does ──
#[derive(Clone, Copy, Debug, PartialEq)]
struct Sample {
    raw: ([i16; 3], [i16; 3]),
    accel: [f64; 3],
    gyro: [f64; 3],
}

struct Rig {
    /// Spans between two IMU samples.
    sample_stride: u64,
    w: Worker,
    k: u64,
    integ: [f64; 2],
    half_track: f64,
    /// Every IMU sample: raw gyro and accelerometer words, and the
    /// accelerometer and gyro values they come from.
    samples: Vec<Sample>,
    speed: Vec<f64>,
    /// Also ask what must not move the sequence: a snapshot, a flush
    /// and a second sample of the same span.
    busy: bool,
}

impl Rig {
    fn new() -> Self {
        let w = Worker::new();
        let m = &robot::active().model;
        let y = |n: &str| m.joints.iter().find(|j| j.name == n).unwrap().origin[1];
        let half_track = (y("drive_left") - y("drive_right")).abs() / 2.0;
        Self { sample_stride: 4, w, k: 0, integ: [0.0; 2], half_track, samples: Vec::new(), speed: Vec::new(), busy: false }
    }

    fn rim(&self) -> [f64; 2] {
        let s = self.w.dynamics.state();
        [0, 1].map(|i| s.wheels[i].speed * self.w.fit.wheel[i])
    }

    /// One span: duty from a PI controller on both rim speeds.
    fn run_pi(&mut self, secs: f64, v: f64, rate: f64) {
        let target = [v - rate * self.half_track, v + rate * self.half_track];
        for _ in 0..(secs / 0.0025).round() as u64 {
            let rim = self.rim();
            let mut duty = [0.0; 2];
            for i in 0..2 {
                let err = target[i] - rim[i];
                self.integ[i] = (self.integ[i] + 0.03 * err).clamp(-1.0, 1.0);
                duty[i] = (self.integ[i] + 0.8 * err).clamp(-1.0, 1.0);
            }
            self.span(duty);
        }
    }

    fn run_duty(&mut self, secs: f64, duty: [f64; 2]) {
        for _ in 0..(secs / 0.0025).round() as u64 {
            self.span(duty);
        }
    }

    fn span(&mut self, duty: [f64; 2]) {
        self.w.step(self.k * SPAN, duty);
        if self.k % self.sample_stride == 1 {
            let Reply::Imu { raw, accel, gyro } = self.w.handle(Request::Imu) else { panic!() };
            self.samples.push(Sample { raw, accel, gyro });
            if self.busy {
                self.w.handle(Request::Snapshot);
                self.w.handle(Request::LidarFlush(self.k * SPAN + 1));
                let again = self.w.handle(Request::Imu);
                let Reply::Imu { raw: raw2, accel: accel2, gyro: gyro2 } = again else { panic!() };
                assert_eq!((raw, accel, gyro), (raw2, accel2, gyro2), "two samples of one span");
            }
            self.speed.push({
                let r = self.rim();
                (r[0] + r[1]) / 2.0
            });
        }
        self.k += 1;
    }
}

// ── scenes with geometry ────────────────────────────────────────

use crate::scene::geometry_files::Ground;
use crate::scene::mesh::{tests::patch, MeshScene};
use crate::scene::floor_relief::Surface;
use std::sync::Arc;

/// A scan of the grid with a relief from `xml`.
fn with_relief(scan: lidar::Lidar, xml: &str, (w, h, cell): (usize, usize, f64), grid: &str, start: [f64; 3]) -> lidar::Lidar {
    let relief = Surface::parse(xml, w, h, cell, grid, start).unwrap();
    scan.attach_ground(Some(Arc::new(Ground { mesh: None, relief: Some(Arc::new(relief)), regions: Vec::new() }))).unwrap()
}

/// A scan whose ground is a mesh of these layers.
fn with_mesh(scan: lidar::Lidar, floor: &[[f64; 9]], walls: &[[f64; 9]], trim: &[[f64; 9]]) -> lidar::Lidar {
    let layer = |rows: &[[f64; 9]]| (!rows.is_empty()).then(|| patch(rows));
    let mesh = MeshScene::new(patch(floor), layer(walls), layer(trim));
    scan.attach_ground(Some(Arc::new(Ground { mesh: Some(Arc::new(mesh)), relief: None, regions: Vec::new() }))).unwrap()
}

#[test]
fn one_way_ramp_joins_a_raised_floor_without_a_second_drop() {
    let grid = room(80, 80);
    let start = [2., 2., 0.];
    let xml = r#"<surface width="80" height="80" cell=".05">
            <platform x="1" y="0" width="2" height="2" rise=".010"/>
            <threshold high="right" x="1" y="2" x2="3" y2="2" width=".045" bevel=".015" height=".010" friction=".28"/>
        </surface>"#;
    let scan = lidar::Lidar::new(80, 80, 0.05, &grid, start, 0, [0.; 3]).unwrap();
    let scan = with_relief(scan, xml, (80, 80, 0.05), &grid, start);
    let mut w = Worker::new();
    w.handle(Request::LoadLidar(Box::new(scan)));
    for (y, level) in [(0.03, 0.), (0.015, 0.005), (0.006, 0.01), (-0.021, 0.01), (-0.04, 0.01)] {
        let d = w.dynamics.floor_ray([0., y, 0.05], [0., 0., -1.], 0.1).unwrap();
        assert!((0.05 - d - level).abs() < 1e-7, "y={y} range={d}");
    }
}

#[test]
fn surface_contacts_reach_bosch_words() {
    let run = |elements: &str| {
        let mut r = Rig::new();
        r.w.noise = imu_noise(false, false);
        let grid = "A".repeat(80 * 40);
        let start = [0.5, 1.0, 0.0];
        let scan = lidar::Lidar::new(80, 40, 0.05, &grid, start, 0, [0.; 3]).unwrap();
        let xml = format!(r#"<surface width="80" height="40" cell=".05">{elements}</surface>"#);
        let scan = with_relief(scan, &xml, (80, 40, 0.05), &grid, start);
        r.w.handle(Request::LoadLidar(Box::new(scan)));
        r.run_duty(0.5, [0.; 2]);
        r.run_pi(5., 0.305, 0.);
        let s = r.w.dynamics.state();
        assert!(s.origin[0] > 1.35);
        (r.samples, s.origin[2])
    };
    let (flat, z) = run("");
    let tile = r#"<tiles zones="A" x=".3" y="0" dx=".6" dy=".6" depth=".00006" span=".018" stagger="0"/>"#;
    let (tiles, _) = run(tile);
    let (rug, high) = run(r#"<rug x="1.3" y=".5" width="1.5" height="1" rise=".007" edge=".025" texture=".0014"/>"#);
    let (_, low) = run(r#"<drain x="2" y="1" drop=".03" polygon=".8 0 3.2 0 3.2 2 .8 2"/>"#);
    assert!(high - z > 0.004 && low - z < -0.024);
    assert_eq!(fingerprint(&tiles), fingerprint(&run(tile).0));
    for series in [&tiles, &rug] {
        assert_eq!(fingerprint(&series[..50]), fingerprint(&flat[..50]));
        let delta = |i: usize| {
            series[120..].iter().zip(&flat[120..]).map(|(a, b)| (a.accel[i] - b.accel[i]).abs()).fold(0., f64::max)
        };
        println!("peak delta Z {}", delta(2));
        assert!(delta(2) > 0.01);
        assert!(series[120..].iter().zip(&flat[120..]).any(|(a, b)| a.raw.1[2] != b.raw.1[2]));
    }
}

/// The rows of a closed angle profile lying across the floor with its
/// edge up, from `y[0]` to `y[1]`, its edge above `x`: two legs `leg`
/// long and `thick` thick at 45°, their ends on the floor. Faces wound
/// outwards.
fn angle_profile(x: f64, y: [f64; 2], leg: f64, thick: f64) -> Vec<[f64; 9]> {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    // The section, its inside on the left going round: outer edge,
    // outer and inner left ends, inner edge, inner and outer right ends.
    let section = [
        (0.0, (leg + thick) * s),
        (-leg * s, thick * s),
        (-(leg - thick) * s, 0.0),
        (0.0, (leg - thick) * s),
        ((leg - thick) * s, 0.0),
        (leg * s, thick * s),
    ];
    let at = |i: usize, y: f64| [x + section[i % 6].0, y, section[i % 6].1];
    let tri = |a: [f64; 3], b: [f64; 3], c: [f64; 3]| [a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]];
    let mut rows = Vec::new();
    for i in 0..6 {
        let (a, b, c, d) = (at(i, y[0]), at(i + 1, y[0]), at(i + 1, y[1]), at(i, y[1]));
        rows.push(tri(a, c, b));
        rows.push(tri(a, d, c));
    }
    for i in 1..5 {
        rows.push(tri(at(0, y[0]), at(i, y[0]), at(i + 1, y[0])));
        rows.push(tri(at(0, y[1]), at(i + 1, y[1]), at(i, y[1])));
    }
    rows
}

/// The robot driven at a commanded 0.305 m/s for 5 s over a flat mesh
/// floor, with an angle profile of 30 mm legs, 3 mm thick (the edge
/// 23.3 mm up), across its path 0.75 m ahead of the axle, or without
/// it. The axle's advance, its advance over the last second, and the
/// share of the last second's steps in which a drive wheel slips.
fn over_the_profile(profile: bool) -> (f64, f64, f64) {
    let mut r = Rig::new();
    r.w.noise = imu_noise(false, false);
    let grid = ".".repeat(60 * 40);
    let start = [0.5, 1.0, 0.0];
    let floor = [[0., 0., 0., 3., 0., 0., 3., 2., 0.], [0., 0., 0., 3., 2., 0., 0., 2., 0.]];
    let trim = if profile { angle_profile(1.25, [0.2, 1.8], 0.030, 0.003) } else { Vec::new() };
    let scan = lidar::Lidar::new(60, 40, 0.05, &grid, start, 0, [0.0; 3]).unwrap();
    r.w.handle(Request::LoadLidar(Box::new(with_mesh(scan, &floor, &[], &trim))));
    r.run_duty(0.5, [0.0; 2]);
    r.run_pi(4.0, 0.305, 0.0);
    let before = r.w.dynamics.state().axle[0];
    let mut slipping = 0;
    for _ in 0..400 {
        r.run_pi(0.0025, 0.305, 0.0);
        let s = r.w.dynamics.state();
        slipping += usize::from(s.wheels[0].slipping || s.wheels[1].slipping);
    }
    let end = r.w.dynamics.state().axle[0];
    (end, end - before, slipping as f64 / 400.0)
}

#[test]
fn an_angle_profile_edge_up_stalls_the_drive_that_bare_floor_lets_pass() {
    let (bare, bare_last, _) = over_the_profile(false);
    let (held, held_last, slip) = over_the_profile(true);
    println!("bare floor: {bare:.4} m, {bare_last:.4} m in the last second");
    println!("profile: {held:.4} m, {held_last:.4} m in the last second, slipping {:.0} %", slip * 100.0);
    // Without the profile the robot runs on well past where it lies.
    assert!(bare > 0.75 + 0.3, "{bare}");
    // With it, the axle stays short of the edge and stops advancing
    // while the drive is still asked for 0.305 m/s.
    assert!(held < 0.75, "{held}");
    assert!(held_last < 0.01, "{held_last}");
}

#[test]
fn a_mesh_scene_replaces_the_grids_floor_walls_and_stair_edge() {
    // A 4 m room in the grid, and a mesh with a wall 0.6 m ahead of
    // the robot, which the grid does not have, a 25 mm deep pit off its
    // path, and floor where the grid's stair edge cuts it.
    let grid = room(80, 80);
    let start = [1.0, 2.0, 0.0];
    let mut floor = Vec::new();
    for (x0, x1, y0, y1, z) in [
        (0.0, 4.0, 0.0, 2.3, 0.0),
        (0.0, 4.0, 2.6, 4.0, 0.0),
        (0.0, 1.1, 2.3, 2.6, 0.0),
        (1.1, 1.5, 2.3, 2.6, -0.025),
        (1.5, 4.0, 2.3, 2.6, 0.0),
    ] {
        floor.push([x0, y0, z, x1, y0, z, x1, y1, z]);
        floor.push([x0, y0, z, x1, y1, z, x0, y1, z]);
    }
    // The wall's face towards the robot, wound to face it.
    let wall = [[1.6, 0.0, 0.0, 1.6, 4.0, 1.0, 1.6, 4.0, 0.0], [1.6, 0.0, 0.0, 1.6, 0.0, 1.0, 1.6, 4.0, 1.0]];
    let scan = lidar::Lidar::new(80, 80, 0.05, &grid, start, 0, [0.0; 3])
        .unwrap()
        .with_sensor(robot::active().scanner());
    let mut w = Worker::new();
    w.handle(Request::SetEdge(Some([1.5, 0.5, 1.5, 3.5])));
    w.handle(Request::LoadLidar(Box::new(with_mesh(scan, &floor, &wall, &[]))));
    // The floor under the robot is the mesh's, at world z = 0, and the
    // grid's walls and stair edge are gone: the floor rays see the pit.
    assert_eq!(w.walls.len(), 0);
    let down = |w: &Worker, x: f64, y: f64| w.dynamics.floor_ray([x, y, 0.05], [0.0, 0.0, -1.0], 0.2);
    assert!((down(&w, 0.0, 0.0).unwrap() - 0.05).abs() < 1e-12);
    assert!((down(&w, 0.3, 0.45).unwrap() - 0.075).abs() < 1e-12);
    assert!((down(&w, 0.7, 0.0).unwrap() - 0.05).abs() < 1e-12);
    // A floor ray meets the mesh's obstacles too.
    assert!((w.dynamics.floor_ray([0.5, 0.0, 0.05], [1.0, 0.0, 0.0], 0.2).unwrap() - 0.1).abs() < 1e-12);
    // Driving straight, the bumper meets the mesh wall at 0.6 m, where
    // the grid has open floor.
    let mut now = 0;
    let events = steps(&mut w, &mut now, 1200, [0.5, 0.5]);
    let bumps = channel(&events, |s| match s {
        Signal::Bumper { closed, .. } => Some(*closed),
        _ => None,
    });
    assert!(bumps.iter().any(|b| b.1), "no bumper contact");
    let s = w.dynamics.state();
    assert!(s.axle[0] < 0.6 - 0.15 && s.axle[0] > 0.6 - 0.25, "{:?}", s.axle);
    assert!(s.touching);
}

#[test]
fn a_relief_over_a_mesh_floor_is_felt_as_over_the_grid_floor() {
    let grid = "A".repeat(80 * 40);
    let start = [0.5, 1.0, 0.0];
    let rug = r#"<rug x="1.3" y=".5" width="1.5" height="1" rise=".007" edge=".025" texture=".0014"/>"#;
    let tile = r#"<tiles zones="A" x=".3" y="0" dx=".6" dy=".6" depth=".00006" span=".018" stagger="0"/>"#;
    let run = |mesh: bool, elements: &str| {
        let mut r = Rig::new();
        r.w.noise = imu_noise(false, false);
        let scan = lidar::Lidar::new(80, 40, 0.05, &grid, start, 0, [0.; 3]).unwrap();
        let xml = format!(r#"<surface width="80" height="40" cell=".05">{elements}</surface>"#);
        let relief = Arc::new(Surface::parse(&xml, 80, 40, 0.05, &grid, start).unwrap());
        let floor = mesh.then(|| {
            let rows = [[0., 0., 0., 4., 0., 0., 4., 2., 0.], [0., 0., 0., 4., 2., 0., 0., 2., 0.]];
            Arc::new(MeshScene::new(patch(&rows), None, None))
        });
        let scan = scan.attach_ground(Some(Arc::new(Ground { mesh: floor, relief: Some(relief.clone()), regions: Vec::new() }))).unwrap();
        r.w.handle(Request::LoadLidar(Box::new(scan)));
        r.run_duty(0.5, [0.; 2]);
        r.run_pi(5., 0.305, 0.);
        // A floor ray down onto the rug, 0.2 m off the robot's path.
        let at = [1.0, 0.3];
        let ray = r.w.dynamics.floor_ray([at[0], at[1], 0.05], [0., 0., -1.], 0.1).unwrap();
        (r.w.dynamics.state().origin[2], r.samples, 0.05 - ray - relief.profile(at[0], at[1])[0])
    };
    let (grid_flat, _, _) = run(false, "");
    let (mesh_flat, mesh_samples, _) = run(true, "");
    let (grid_rug, _, grid_ray) = run(false, rug);
    let (mesh_rug, rug_samples, mesh_ray) = run(true, rug);
    let (_, tile_samples, _) = run(true, tile);
    println!("rise on the rug: grid {:.6} m, mesh {:.6} m", grid_rug - grid_flat, mesh_rug - mesh_flat);
    // The rug lifts the robot by about its 7 mm over either floor, and a
    // floor ray meets its surface.
    assert!(grid_rug - grid_flat > 0.004 && mesh_rug - mesh_flat > 0.004);
    assert!(((grid_rug - grid_flat) - (mesh_rug - mesh_flat)).abs() < 0.001);
    assert!(grid_ray.abs() < 1e-9 && mesh_ray.abs() < 1e-9, "{grid_ray} {mesh_ray}");
    // Over the mesh too, the relief reaches the IMU words.
    for series in [&rug_samples, &tile_samples] {
        assert!(series[120..].iter().zip(&mesh_samples[120..]).any(|(a, b)| a.raw.1[2] != b.raw.1[2]));
    }
}

// ── floor regions ───────────────────────────────────────────────

/// The rug ahead of the robot, the robot at (1, 2) heading +X: map
/// metres `[x0, y0, x1, y1]`.
const RUG: [f64; 4] = [1.2, 1.0, 2.2, 3.0];

/// A 4 m room whose mesh floor carries rigid 7 mm slabs with square
/// edges (`[x0, y0, x1, y1]`, map metres), the robot at (1, 2) heading
/// +X, and a surface file of the elements `regions`, loaded as a scene
/// loads it.
fn slab_room(slabs: &[[f64; 4]], regions: &str) -> lidar::Lidar {
    use crate::physics::dynamics::rug_rig::{prism, rug_profile};
    let grid = room(80, 80);
    let start = [1.0, 2.0, 0.0];
    let mut floor = crate::scene::mesh::tests::square(4.0, 0.0).to_vec();
    for &[x0, y0, x1, y1] in slabs {
        let half = (y1 - y0) / 2.0;
        prism(&mut floor, [x0, y0 + half], 0.0, &rug_profile(0.007, x1 - x0, 0.0), [-half, half]);
    }
    let mesh = MeshScene::new(patch(&floor), None, None);
    let xml = format!(r#"<surface width="80" height="80" cell=".05">{regions}</surface>"#);
    let surface = Surface::parse(&xml, 80, 80, 0.05, &grid, start).unwrap();
    let regions = Ground::resolve_regions(&mesh, &surface.regions, &robot::active().model.floor_friction).unwrap();
    let ground = Ground { mesh: Some(Arc::new(mesh)), relief: None, regions };
    let scan = lidar::Lidar::new(80, 80, 0.05, &grid, start, 0, [0.0; 3]).unwrap().with_sensor(robot::active().scanner());
    scan.attach_ground(Some(Arc::new(ground))).unwrap()
}

/// A region of `surface` on the slab `[x0, y0, x1, y1]`, drawn by its edges.
fn region(surface: &str, [x0, y0, x1, y1]: [f64; 4]) -> String {
    format!(r#"<region surface="{surface}" x="{x0}" y="{y0}" width="{}" height="{}"/>"#, x1 - x0, y1 - y0)
}

/// The robot in `scan`, at rest for 0.5 s, then driven straight at
/// 0.06 m/s on both wheels for `seconds`: every step's axle, height,
/// attitude and wheel speeds, and the rig.
fn drive_straight(scan: lidar::Lidar, seconds: f64) -> (Vec<[f64; 8]>, Rig) {
    let mut r = Rig::new();
    r.w.noise = imu_noise(false, false);
    r.w.handle(Request::LoadLidar(Box::new(scan)));
    r.run_duty(0.5, [0.0; 2]);
    let mut trace = Vec::new();
    for _ in 0..(seconds / 0.0025).round() as usize {
        r.run_pi(0.0025, 0.06, 0.0);
        let s = r.w.dynamics.state();
        let [roll, pitch, yaw] = s.attitude;
        trace.push([s.axle[0], s.axle[1], s.origin[2], roll, pitch, yaw, s.wheels[0].speed, s.wheels[1].speed]);
    }
    (trace, r)
}

#[test]
fn a_robot_held_at_a_rug_edge_climbs_when_the_rug_is_carpet() {
    // A 35 mm tyre on a 7 mm corner needs μ ≥ 0.75 to climb at walking
    // pace without momentum. On the floor's laminate (the model's first
    // surface, 0.70) both drive wheels slip on the corner; with the rug
    // declared the model's low-pile carpet (0.88, static) the robot gets
    // up and carries on.
    let (held, _) = drive_straight(slab_room(&[RUG], ""), 8.0);
    let [end, _, z, ..] = *held.last().unwrap();
    assert!(end < 0.2 - 0.015 && z < 0.001, "held at the edge: axle x {end:.3} z {z:.4}");
    assert!(held[held.len() - 1200..].iter().all(|r| (r[0] - end).abs() < 0.002), "and stays there");
    let (up, _) = drive_straight(slab_room(&[RUG], &region("low_pile_carpet", RUG)), 8.0);
    let [end, _, z, ..] = *up.last().unwrap();
    assert!(end > 0.45 && (z - 0.007).abs() < 0.001, "on the rug: axle x {end:.3} z {z:.4}");
}

#[test]
fn a_floor_region_acts_inside_its_outline_only() {
    // Six seconds towards the rug, the drive wheels on its corner from
    // about 3.5 s: a carpet region on another slab off the path, or the
    // rug declared the floor's own surface, leave the run as it is
    // without regions, step for step; the rug declared carpet does not.
    let away = [3.2, 0.1, 3.7, 0.6];
    let (plain, _) = drive_straight(slab_room(&[RUG, away], ""), 6.0);
    let (beside, _) = drive_straight(slab_room(&[RUG, away], &region("low_pile_carpet", away)), 6.0);
    assert!(plain == beside, "a region away from the robot changes nothing");
    let (laminate, _) = drive_straight(slab_room(&[RUG, away], &region("laminate_wood", RUG)), 6.0);
    assert!(plain == laminate, "a region of the floor's own surface changes nothing");
    let (carpet, _) = drive_straight(slab_room(&[RUG, away], &region("low_pile_carpet", RUG)), 6.0);
    let first = plain.iter().zip(&carpet).position(|(a, b)| a != b).expect("the rug's own surface acts");
    assert!(plain[first][0] > 0.15, "first apart with the wheels at the rug: axle x {:.3}", plain[first][0]);
}

#[test]
fn the_floor_sensors_read_the_same_on_a_floor_region() {
    // Standing on a slab of carpet: the floor sensors see the mesh
    // floor as without the region. The floor collider is not marked as
    // a floor that carries a relief, whose rays would look for the
    // relief instead.
    let under = [0.5, 1.5, 1.5, 2.5];
    let (_, plain) = drive_straight(slab_room(&[under], ""), 0.0);
    let (_, carpet) = drive_straight(slab_room(&[under], &region("low_pile_carpet", under)), 0.0);
    assert_eq!(plain.w.missing, 0, "floor under every sensor");
    assert_eq!(plain.w.missing, carpet.w.missing);
    assert_eq!(plain.w.reading.floor, carpet.w.reading.floor);
    for w in [&plain.w, &carpet.w] {
        // World z = 0 is the slab's top under the robot.
        let down = |x: f64| w.dynamics.floor_ray([x, 0.0, 0.05], [0.0, 0.0, -1.0], 0.2).unwrap();
        assert!((down(0.3) - 0.05).abs() < 1e-9 && (down(0.8) - 0.057).abs() < 1e-9, "{} {}", down(0.3), down(0.8));
    }
}

#[test]
fn standing_still_the_imu_words_hold_on_the_default_and_a_mesh_floor() {
    // The narrow treads rock a standing robot a little (`dynamics`:
    // 5e-5 rad/s on the default floor). Over 2 s at rest, after 1 s of
    // settling, the gyroscope's words do not move and the
    // accelerometer's by at most 2 counts, on the default floor or on a
    // mesh floor, which keeps the shoulders' contact pairs.
    for mesh in [false, true] {
        let mut r = Rig::new();
        r.w.noise = imu_noise(false, false);
        if mesh {
            let (w, h, cell) = (200, 120, 0.05);
            let start = [2.0, 3.0, 0.0];
            let scan = lidar::Lidar::new(w, h, cell, &".".repeat(w * h), start, 0, [0.0; 3]).unwrap();
            let floor = MeshScene::new(patch(&crate::scene::mesh::tests::square(10.0, 0.0)), None, None);
            let ground = Ground { mesh: Some(Arc::new(floor)), relief: None, regions: Vec::new() };
            r.w.handle(Request::LoadLidar(Box::new(scan.attach_ground(Some(Arc::new(ground))).unwrap())));
        }
        r.run_duty(1.0, [0.0; 2]);
        let from = r.samples.len();
        let mut peak = [0.0_f64; 3];
        for _ in 0..800 {
            r.run_duty(0.0025, [0.0; 2]);
            for (p, w) in peak.iter_mut().zip(r.w.dynamics.state().angular_velocity) {
                *p = p.max(w.abs());
            }
        }
        let samples = &r.samples[from..];
        let spread = |word: fn(&Sample) -> [i16; 3]| -> [i32; 3] {
            std::array::from_fn(|i| {
                let values = samples.iter().map(|s| i32::from(word(s)[i]));
                values.clone().max().unwrap() - values.min().unwrap()
            })
        };
        let (gyro, accel) = (spread(|s| s.raw.0), spread(|s| s.raw.1));
        println!(
            "{}: chassis up to {:.1e} {:.1e} {:.1e} rad/s over {} samples; gyroscope words move by {gyro:?}, \
             accelerometer words by {accel:?} counts; last {:?}",
            if mesh { "mesh floor" } else { "default floor" },
            peak[0],
            peak[1],
            peak[2],
            samples.len(),
            samples.last().unwrap().raw
        );
        assert!(peak.iter().all(|w| *w < 1e-4), "{peak:?}");
        assert_eq!(gyro, [0; 3]);
        assert!(accel.iter().all(|a| *a <= 2), "{accel:?}");
    }
}

#[path = "tests/default_scene.rs"]
mod default_scene;
#[path = "tests/probes/mesh_probe.rs"]
mod mesh_probe;

#[path = "tests/probes/step_probe.rs"]
mod step_probe;

#[path = "tests/probes/wheel_probe.rs"]
mod wheel_probe;

#[test]
#[ignore = "reads a local surface probe description"]
fn surface_probe() {
    // `SWEEPERSIM_PROBE` names a directory with `grid` (raw, no newline),
    // `surface.xml` and `routes`: NAME W H CELL X Y YAW SECONDS AX AY BX
    // BY per line. Paired CSV files, without and with the surface, go
    // to the same directory.
    let path = std::path::PathBuf::from(std::env::var_os("SWEEPERSIM_PROBE").unwrap());
    let grid = std::fs::read_to_string(path.join("grid")).unwrap();
    let routes = std::fs::read_to_string(path.join("routes")).unwrap();
    for row in routes.lines() {
        let (name, spec) = row.split_once(' ').unwrap();
        let v: Vec<f64> = spec.split_whitespace().map(|s| s.parse().unwrap()).collect();
        for active in [false, true] {
            let mut r = Rig::new();
            r.sample_stride = 8;
            r.w.noise = imu_noise(false, false);
            let mut scan =
                lidar::Lidar::new(v[0] as usize, v[1] as usize, v[2], &grid, [v[3], v[4], v[5]], 0, [0.; 3]).unwrap();
            if active {
                let ground = crate::scene::geometry_files::GroundSpec { surface: Some(path.join("surface.xml")), ..Default::default() };
                scan = scan.with_ground(&ground).unwrap();
            }
            r.w.handle(Request::LoadLidar(Box::new(scan)));
            r.w.handle(Request::SetEdge(Some([v[7], v[8], v[9], v[10]])));
            r.run_duty(0.5, [0.; 2]);
            let mut csv = String::from("time,x,y,z,az,gx,gy,raw_z,cliff,contact,rim_l,rim_r,slip_l,slip_r,bumper,yaw\n");
            for i in 0..(v[6] * 50.) as usize {
                r.run_pi(0.02, 0.305, 0.);
                let s = r.w.dynamics.state();
                let a = r.samples.last().unwrap();
                let (sn, cs) = v[5].sin_cos();
                let [u, b, z] = s.axle;
                csv.push_str(&format!(
                    "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}\n",
                    i as f64 / 50.,
                    v[3] + cs * u - sn * b,
                    v[4] + sn * u + cs * b,
                    z,
                    a.accel[2],
                    a.gyro[0],
                    a.gyro[1],
                    a.raw.1[2],
                    r.w.missing,
                    s.touching,
                    r.rim()[0],
                    r.rim()[1],
                    s.wheels[0].slipping,
                    s.wheels[1].slipping,
                    -s.bumper,
                    s.attitude[2] + v[5]
                ));
            }
            std::fs::write(path.join(format!("{name}-{active}.csv")), csv).unwrap();
        }
    }
}

/// FNV-1a over the bits of every sample.
fn fingerprint(samples: &[Sample]) -> u64 {
    let mut hash = 0xCBF2_9CE4_8422_2325u64;
    let mut eat = |bytes: &[u8]| {
        for b in bytes {
            hash = (hash ^ u64::from(*b)).wrapping_mul(0x0000_0100_0000_01B3);
        }
    };
    for s in samples {
        s.raw.0.iter().chain(&s.raw.1).for_each(|w| eat(&w.to_le_bytes()));
        s.accel.iter().chain(&s.gyro).for_each(|v| eat(&v.to_bits().to_le_bytes()));
    }
    hash
}

/// A drive with every phase the IMU sees: rest, acceleration, a
/// straight line, an arc, a reversal and a stop.
fn drive(rig: &mut Rig) {
    rig.run_duty(0.5, [0.0; 2]);
    rig.run_pi(2.0, 0.3, 0.0);
    rig.run_pi(2.0, 0.3, 0.05);
    rig.run_duty(1.0, [-0.6, -0.6]);
    rig.run_duty(1.0, [0.0; 2]);
}

/// The S50's IMU figures with noise and vibration switched on or off, as
/// a copy of the model file with the two flags edited would have them.
fn imu_noise(noise: bool, vibration: bool) -> imu::Noise {
    let mut figures = robot::active().model.sensors.iter().find_map(|s| s.imu).unwrap();
    figures.noise_enabled = noise;
    figures.vibration.enabled = vibration;
    imu::Noise::new(Some(figures), 0x5EED)
}

/// Share of comparisons with the sample four before (40 ms) in which
/// every accelerometer axis differs by at most the firmware's 25 mg.
fn share_within_25_mg(samples: &[Sample]) -> f64 {
    let mg = |a: i16, b: i16| f64::from((i32::from(a) - i32::from(b)).abs()) * 1000.0 / 16384.0;
    let pairs = samples.len() - 4;
    let quiet = (4..samples.len())
        .filter(|n| (0..3).all(|i| mg(samples[*n].raw.1[i], samples[n - 4].raw.1[i]) <= 25.0))
        .count();
    quiet as f64 / pairs as f64
}

#[test]
#[cfg_attr(
    debug_assertions,
    ignore = "fixture recorded with the release profile: unoptimised builds differ in the last printed digit (sin_cos is lowered differently); run with --release"
)]
fn imu_with_the_shipped_model_matches_the_sequence_recorded_before_the_noise_work() {
    // Recorded on 6c73859, before the noise became a function of the
    // tick and the vibration existed.
    let mut rig = Rig::new();
    drive(&mut rig);
    assert_eq!(rig.samples.len(), 650);
    let raw: Vec<_> = rig.samples.iter().skip(60).step_by(37).take(6).map(|s| s.raw).collect();
    assert_eq!(
        raw,
        [
            ([0, -68, 0], [1746, 0, 16401]),
            ([0, -5, 0], [234, 0, 16383]),
            ([0, 0, 0], [21, 0, 16383]),
            ([0, 0, 0], [-6, 0, 16384]),
            ([0, 0, 0], [-9, 0, 16384]),
            ([0, 0, 0], [-9, 0, 16384]),
        ]
    );
    // The fingerprint includes raw f64 bits. MSVC's release math differs
    // in low bits. This value comes from the original, unported physics
    // on x64 Windows. The raw sensor words above are common to both.
    let expected = if cfg!(all(target_arch = "x86_64", target_os = "windows", target_env = "msvc")) {
        0xbd12_d507_cebd_be65
    } else if cfg!(all(target_arch = "x86_64", target_os = "linux", target_env = "gnu")) {
        // Fedora x86_64, measured on the original engine, same raw IMU words.
        0x293d_063a_d3a4_aaac
    } else {
        0x16e0_7208_7e2f_7f39
    };
    assert_eq!(fingerprint(&rig.samples), expected);
    // Switching the parts on and off again does not leave a trace.
    let mut rig = Rig::new();
    rig.w.noise = imu_noise(false, false);
    drive(&mut rig);
    assert_eq!(fingerprint(&rig.samples), expected);
}

#[test]
fn imu_vibration_repeats_whatever_else_is_asked() {
    let run = |busy: bool| {
        let mut rig = Rig::new();
        rig.busy = busy;
        rig.w.noise = imu_noise(true, true);
        drive(&mut rig);
        rig.samples
    };
    let (a, b, busy) = (run(false), run(false), run(true));
    assert_eq!(a, b, "two runs");
    assert_eq!(a, busy, "questions in between");
    assert_ne!(fingerprint(&a), 0x16e0_7208_7e2f_7f39);
}

#[test]
fn imu_vibration_breaks_the_firmwares_rest_test_only_while_the_drive_runs() {
    // Active, 100 mg: almost no 40 ms comparison within 25 mg on all axes.
    let mut rig = Rig::new();
    rig.w.noise = imu_noise(false, true);
    rig.run_pi(3.0, 0.3, 0.0);
    let from = rig.samples.len();
    rig.run_pi(20.0, 0.3, 0.0);
    let active = share_within_25_mg(&rig.samples[from..]);
    // At rest, 2 mg: nearly all.
    let mut rig = Rig::new();
    rig.w.noise = imu_noise(false, true);
    rig.run_duty(1.0, [0.0; 2]);
    let from = rig.samples.len();
    rig.run_duty(20.0, [0.0; 2]);
    let rest = share_within_25_mg(&rig.samples[from..]);
    println!("comparisons within 25 mg: driving {:.3} %, at rest {:.3} %", active * 100.0, rest * 100.0);
    assert!(active < 0.01, "{active}");
    assert!(rest > 0.95, "{rest}");
    // Without the vibration the same drive passes the test every time.
    let mut rig = Rig::new();
    rig.run_pi(3.0, 0.3, 0.0);
    let from = rig.samples.len();
    rig.run_pi(20.0, 0.3, 0.0);
    assert_eq!(share_within_25_mg(&rig.samples[from..]), 1.0);
}

#[test]
fn a_wheel_still_turning_after_the_duty_is_cut_counts_as_active() {
    let mut rig = Rig::new();
    rig.w.noise = imu_noise(false, true);
    rig.run_pi(3.0, 0.3, 0.0);
    // Duty zero from here: the wheels coast down.
    let step = rig.samples.len();
    rig.run_duty(0.05, [0.0; 2]);
    let span = rig.w.span.as_ref().unwrap();
    assert!(span.duty == [0.0; 2] && span.wheels.iter().any(|v| v.abs() > imu::DRIVE_TURNING), "{:?}", span.wheels);
    assert!(imu::Activity::of_drive(span.duty, span.wheels).any());
    assert!(step < rig.samples.len());
    rig.run_duty(5.0, [0.0; 2]);
    let span = rig.w.span.as_ref().unwrap();
    assert!(!imu::Activity::of_drive(span.duty, span.wheels).any(), "{:?}", span.wheels);
}

// ── Request::Tick ──

/// The instants a 1 ms control loop talks to the worker in `ms`
/// milliseconds, with the duty of each millisecond: the start of every
/// millisecond, and a boundary that falls inside one.
fn instants(duty: impl Fn(u64) -> [f64; 2], ms: u64) -> Vec<(u64, [f64; 2])> {
    let mut out = Vec::new();
    for m in 0..ms {
        let tick = m * 72_000;
        out.push((tick, duty(m)));
        let boundary = tick.next_multiple_of(SPAN);
        if boundary > tick && boundary < tick + 72_000 {
            out.push((boundary, duty(m)));
        }
    }
    out
}

/// 3 s: forward into the east wall, a reversal, then a turn.
fn schedule(m: u64) -> [f64; 2] {
    match m {
        0..=39 => [0.0; 2],
        40..=1499 => [0.8, 0.8],
        1500..=2099 => [-0.5, -0.5],
        _ => [0.6, -0.3],
    }
}

/// What one tick leaves behind, as text that is equal when the bits are.
fn tick_state(r: &TickReply) -> String {
    format!("{r:?}")
}

#[test]
fn tick_gives_the_physics_of_the_separate_requests_bit_for_bit() {
    let start = [3.4, 2.0, 0.0];
    let (mut one, mut six) = (in_room(start), in_room(start));
    let (mut a, mut b) = (Vec::new(), Vec::new());
    let (mut edges, mut rays, mut samples, mut presses) = (0, 0, 0, 0);
    for (n, (now, duty)) in instants(schedule, 3000).into_iter().enumerate() {
        let imu = n % 4 == 1;
        let illuminated = n % 7 != 0;
        let Reply::Tick(r) = one.handle(Request::Tick { now, duty, illuminated, imu }) else { panic!() };
        // The same, one request each.
        let boundary = six.span.as_ref().map_or(true, |s| now >= s.path.start + SPAN);
        let events = if boundary {
            let Reply::Step(s) = six.handle(Request::Step { supply_v: None, now, duty, illuminated }) else { panic!() };
            s.events
        } else {
            Vec::new()
        };
        let Reply::Observation { pose, rays: seen, .. } = six.handle(Request::Observe(now)) else { panic!() };
        let sample = imu.then(|| {
            let Reply::Imu { raw, accel, gyro } = six.handle(Request::Imu) else { panic!() };
            (raw, accel, gyro)
        });
        let Reply::Snapshot(snap) = six.handle(Request::Snapshot) else { panic!() };
        let want = TickReply {
            captured: None,
            stimuli: Stimuli { events },
            imu: sample,
            pose: snap.pose,
            z: snap.z,
            roll: snap.roll,
            pitch: snap.pitch,
            scene_pose: pose,
            wheels: snap.wheels,
            pulses: snap.pulses,
            contact: snap.contact,
            bumper: snap.bumper,
            cliff: snap.cliff,
            compression: snap.compression,
            rays: seen,
        };
        edges += want.stimuli.events.len();
        rays += want.rays.len();
        samples += usize::from(want.imu.is_some());
        presses += usize::from(want.bumper != 0);
        a.push(tick_state(&r));
        b.push(tick_state(&want));
    }
    // The run has something to compare: edges, rays, samples, a bumper
    // press, and a reversal.
    assert!(edges > 500 && rays > 700 && samples > 800 && presses > 100, "{edges} {rays} {samples} {presses}");
    let first = a.iter().zip(&b).position(|(x, y)| x != y);
    assert_eq!(first, None, "{:?}\n{:?}", first.map(|i| &a[i]), first.map(|i| &b[i]));
    assert_eq!(a.len(), b.len());
    // Where the robot ended up is the same too, bit for bit.
    assert_eq!(format!("{:?}", one.body()), format!("{:?}", six.body()));
    let last = &a[a.len() - 1];
    assert!(last.contains("scene_pose: Some"), "{last}");
}

#[test]
fn tick_between_boundaries_only_observes_and_off_schedule_is_refused() {
    let mut w = in_room([2.0, 2.0, 0.0]);
    let Reply::Tick(first) = w.handle(Request::Tick { now: 0, duty: [0.5; 2], illuminated: true, imu: false }) else {
        panic!()
    };
    assert!(first.imu.is_none());
    // Inside the span: no step, whatever duty is given.
    let before = w.path().to;
    let Reply::Tick(inside) = w.handle(Request::Tick { now: 72_000, duty: [-1.0; 2], illuminated: false, imu: true }) else {
        panic!()
    };
    assert!(inside.stimuli.events.is_empty() && inside.imu.is_some());
    assert_eq!(w.path().to, before);
    assert!(w.illuminated);
    let Reply::Tick(at_end) = w.handle(Request::Tick { now: SPAN, duty: [0.5; 2], illuminated: true, imu: false }) else {
        panic!()
    };
    assert!(at_end.pose[0] > inside.pose[0]);
    // Skipping a boundary is the schedule error `Step` reports.
    let skipped = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        w.handle(Request::Tick { now: 3 * SPAN, duty: [0.5; 2], illuminated: true, imu: false });
    }));
    assert!(skipped.is_err());
}

/// Cost of a control tick: the six separate requests against one
/// `Tick`, in the worker alone and through the channel pair. Run with
/// `cargo test --release -p sim-core --lib tick_cost -- --ignored --nocapture`.
#[test]
#[ignore]
fn tick_cost() {
    use std::time::Instant;
    let start = [3.4, 2.0, 0.0];
    let work = instants(schedule, 3000);
    let scan = || {
        lidar::Lidar::new(80, 80, 0.05, &room(80, 80), start, 0, [0.0; 3])
            .unwrap()
            .with_sensor(robot::active().scanner())
    };
    // Six requests: step at a boundary, flush, observe, IMU, snapshot, clear.
    let separate = |send: &mut dyn FnMut(Request) -> Reply| {
        for (n, (now, duty)) in work.iter().enumerate() {
            if *now % SPAN == 0 {
                send(Request::Step { supply_v: None, now: *now, duty: *duty, illuminated: true });
            }
            send(Request::LidarFlush(*now));
            send(Request::Observe(*now));
            if n % 4 == 1 {
                send(Request::Imu);
            }
            send(Request::Snapshot);
            send(Request::LidarClearDelta);
        }
    };
    let batched = |send: &mut dyn FnMut(Request) -> Reply| {
        for (n, (now, duty)) in work.iter().enumerate() {
            send(Request::Tick { now: *now, duty: *duty, illuminated: true, imu: n % 4 == 1 });
        }
    };
    let requests = |flow: &dyn Fn(&mut dyn FnMut(Request) -> Reply)| {
        let mut count = 0;
        flow(&mut |r| {
            count += 1;
            { let _ = r; Reply::Ok }
        });
        count
    };
    println!(
        "{} instants; requests: separate {}, tick {}",
        work.len(),
        requests(&separate),
        requests(&batched)
    );
    for round in 0..3 {
        let mut times = Vec::new();
        for batch in [false, true] {
            // In the worker alone: the handler called directly.
            let mut w = Worker::new();
            w.handle(Request::LoadLidar(Box::new(scan())));
            let began = Instant::now();
            let mut call = |r| w.handle(r);
            if batch { batched(&mut call) } else { separate(&mut call) }
            let direct = began.elapsed();
            // Through the thread: every request a hand-off.
            let handle = PhysicsHandle::new();
            handle.send(Request::LoadLidar(Box::new(scan())));
            let began = Instant::now();
            let mut call = |r| handle.send(r);
            if batch { batched(&mut call) } else { separate(&mut call) }
            times.push((direct, began.elapsed()));
        }
        let per = |d: std::time::Duration| d.as_secs_f64() * 1e6 / work.len() as f64;
        println!(
            "round {round}: worker alone: separate {:.1} µs, tick {:.1} µs per instant; through the channels: separate {:.1} µs, tick {:.1} µs",
            per(times[0].0), per(times[1].0), per(times[0].1), per(times[1].1)
        );
    }
}

#[test]
fn a_lifted_robot_hangs_level_and_stands_again_where_it_is_put() {
    let mut w = in_room([1.0, 1.0, 0.0]);
    let mut now = 0;
    steps(&mut w, &mut now, 40, [0.3, 0.3]);
    w.handle(Request::Disturb(crate::physics::disturbances::Disturbance::Lift(true)));
    steps(&mut w, &mut now, 800, [0.3, 0.3]);
    let s = *w.dynamics.state();
    assert_eq!(w.touch.wheel_drop, [true; 2]);
    assert!((s.axle[2] - LIFT_HEIGHT).abs() < 0.02, "{:?}", s.axle);
    assert!(s.attitude[0].abs() < 0.05 && s.attitude[1].abs() < 0.05, "{:?}", s.attitude);
    w.handle(Request::Disturb(crate::physics::disturbances::Disturbance::Place([2.0, 1.5, 1.0])));
    steps(&mut w, &mut now, 400, [0.0, 0.0]);
    let pose = w.lidar.as_ref().unwrap().to_scene(w.body().pose);
    assert!((pose[0] - 2.0).hypot(pose[1] - 1.5) < 0.02 && (pose[2] - 1.0).abs() < 0.05, "{pose:?}");
    assert_eq!(w.touch.wheel_drop, [false; 2]);
}

#[test]
fn simulated_sampling_has_no_drift() {
    let ticks: Vec<_> = (1..=4000).filter(|&n| record_step(n)).map(|n| (n-1)*SPAN).collect();
    assert_eq!(ticks.len(), 600);
    for (i,t) in ticks.into_iter().enumerate() {
        let target = i as u64 * 1_200_000;
        assert!(t >= target && t < target + SPAN);
    }
}
