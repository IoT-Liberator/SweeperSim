// SPDX-License-Identifier: Apache-2.0
//! What the worker publishes for a viewer, which changes nothing it replies.

use super::*;

#[test]
fn the_true_state_is_published_at_every_step_and_changes_nothing() {
    let slot = std::sync::Arc::<true_pose::Slot>::default();
    let run = |publish: bool| {
        let mut w = in_room([1.0, 1.0, 0.0]);
        if publish {
            w.truth = true_pose::Writer::begin(slot.clone());
        }
        w.handle(Request::SetTable {
            at: 0,
            table: lidar::Table {
                driven: true,
                rpm: 300.0,
                start: None,
            },
        });
        let (mut now, mut seen, mut heads) = (0, Vec::new(), Vec::new());
        for _ in 0..80 {
            w.step(now, [0.3, 0.3]);
            if let Some(t) = slot.read().filter(|_| publish) {
                // The optical plane is where the model puts the scanner.
                assert!(
                    (t.scanner_z - 0.088).abs() < 0.01 && t.floor_z == 0.0,
                    "{} {}",
                    t.scanner_z,
                    t.floor_z
                );
                seen.push((t.sequence, t.ticks, t.pose, t.flags));
                heads.push(t.head);
            }
            now += SPAN;
        }
        let Reply::Snapshot(snap) = w.handle(Request::LidarFlushSnapshot(now)) else {
            panic!()
        };
        (
            seen,
            heads,
            format!("{:?} {:?}", snap.pose, snap.rays.len()),
        )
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
    assert!(
        seen[79].2[0] > seen[0].2[0] + 0.01 && seen[0].2[0] > 0.9,
        "scene coordinates: {:?}",
        seen[0].2
    );
    // 300 rpm: 1.8 degrees per millisecond, 4.5 degrees per step.
    let turned = |a: f64, b: f64| (b - a).rem_euclid(std::f64::consts::TAU);
    for pair in heads.windows(2) {
        let d = turned(pair[0], pair[1]);
        let d = d.min(std::f64::consts::TAU - d);
        assert!((d - 4.5_f64.to_radians()).abs() < 0.02, "head step {d}");
    }
}

#[test]
fn robot_live_counts_measured_bearings_across_drain_stop_and_restart() {
    let mut w = in_room([1., 1., 0.]);
    start_viewer(&mut w, &Default::default(), false);
    let mut rays = 0;
    for k in 0..=86 {
        let now = k * SPAN;
        if k == 81 || k == 83 {
            let rpm = if k == 81 { 0. } else { 300. };
            w.handle(Request::SetTable {
                at: now,
                table: lidar::Table {
                    driven: rpm > 0.,
                    rpm,
                    start: None,
                },
            });
            w.handle(Request::LidarClearDelta);
            rays = 0;
        }
        let Reply::Step(step) = w.handle(Request::Step {
            supply_v: None,
            now,
            duty: [0.; 2],
            brushes: [false; 2],
            fan: false,
        }) else {
            panic!()
        };
        let row = step.live.unwrap();
        let Reply::Observation { rays: delta, .. } = w.handle(Request::Observe(now)) else {
            panic!()
        };
        rays += delta.len() as u64;
        assert_eq!(row.rays, rays.min(360));
        assert_eq!(
            row.flags & true_pose::FLAG_SPINNING != 0,
            !(81..83).contains(&k)
        );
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
    let mut quiet = in_room([1.0, 1.0, 0.3]);
    let mut viewed = in_room([1.0, 1.0, 0.3]);
    let readouts = std::sync::Arc::<Readouts>::default();
    start_viewer(&mut viewed, &readouts, false);
    // The physics hands the row to its caller and publishes nothing.
    let mut latest = None;
    let mut sequence = 0;
    // The native controller requests samples every ms, with a separate
    // unsampled step at each intermediate half-ms physics boundary.
    for ms in 0..=50 {
        let end = ms * crate::tick::PER_MS;
        let duty = if ms == 0 { [0.; 2] } else { [-0.3, 0.45] };
        if ms % 5 == 3 {
            let at = end - crate::tick::PER_MS / 2;
            let inside = viewed.tick(at, duty, [false; 2], false, false);
            assert_eq!(
                tick_state(&quiet.tick(at, duty, [false; 2], false, false)),
                tick_state(&inside)
            );
            assert!(
                inside.live.is_none(),
                "intermediate step leaked as an MCU sample"
            );
        }
        let expected = quiet.tick(end, duty, [false; 2], false, true);
        let mut actual = viewed.tick(end, duty, [false; 2], false, true);
        let row = actual.live.take();
        assert_eq!(tick_state(&actual), tick_state(&expected));
        latest = row.or(latest);
        let row = latest.unwrap();
        if ms % 5 == 0 || ms % 5 == 3 {
            sequence += 1;
            assert_eq!(row.ticks, end);
            assert_eq!(row.pose, actual.scene_pose.unwrap());
            assert_eq!(row.pulses, actual.pulses);
            assert_eq!(row.rim, actual.wheels);
            assert_eq!(row.duty, duty);
            assert_eq!(
                (row.bumper, row.cliff),
                (actual.bumper.into(), actual.cliff.into())
            );
            assert_eq!((row.raw_gyro, row.raw_accel), actual.imu.unwrap().raw);
            assert_eq!(row.imu_hz, 1000);
            assert_eq!(
                row.flags,
                0xf00
                    | latest_io::SIL
                    | latest_io::IMU_VALID
                    | true_pose::FLAG_HEAD
                    | true_pose::FLAG_SPINNING
            );
            assert!((row.rpm - 300.).abs() < 1e-9);
        }
        assert_eq!((row.sequence, row.epoch), (sequence, 0));
    }

    // An MCU alone beside it supplies its own rows and none of this robot's.
    start_viewer(&mut quiet, &Default::default(), true);
    let Reply::Step(step) = quiet.handle(Request::Step {
        supply_v: None,
        now: 21 * SPAN,
        duty: [0.; 2],
        brushes: [false; 2],
        fan: false,
    }) else {
        panic!()
    };
    assert!(step.live.is_some());
    assert_eq!(readouts.live.read(), None);
}

#[test]
fn physics_history_follows_the_actual_joints_and_springs_of_each_model() {
    for id in description::builtin_model_ids() {
        let selected = description::resolve_value(id).unwrap();
        let model = &selected.robot.model;
        let mut w = Worker::with_model(model);
        let code = model.profile;
        let readouts = std::sync::Arc::<Readouts>::default();
        start_viewer(&mut w, &readouts, true);
        let run = w.truth.identity().0;
        let mut previous = None;
        let mut moved = false;
        for k in 0..80 {
            let s = *w.dynamics.state();
            let roller = w.dynamics.roller_angle().unwrap();
            let turn = w.body().rotation();
            w.step(k * SPAN, [0.2, 0.6]);
            let result = readouts.history.read(run, k, 1, |_, t| {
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
                    let free = model.travel()[i].height(j.spring_reference);
                    assert_eq!(t.compression[i], s.suspension[i] - free);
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
    let readouts = std::sync::Arc::<Readouts>::default();
    let run = |viewed| {
        let mut w = in_room([1.0, 1.0, 0.0]);
        if viewed {
            start_viewer(&mut w, &readouts, false);
        }
        w.handle(Request::SetTable {
            at: 0,
            table: lidar::Table {
                driven: true,
                rpm: 300.0,
                start: None,
            },
        });
        let mut replies = Vec::new();
        // Only the viewed run is handed a viewer's row.
        let unviewed = |mut tick: TickReply| {
            tick.live = None;
            format!("{tick:?}")
        };
        for k in 0..160 {
            let now = k * SPAN;
            replies.push(unviewed(w.tick(now, [0.25, 0.52], [false; 2], false, true)));
        }
        let Reply::Snapshot(s) = w.handle(Request::LidarFlushSnapshot(160 * SPAN)) else {
            panic!()
        };
        replies.push(format!("{s:?}"));
        replies
    };
    let without = run(false);
    let done = AtomicBool::new(false);
    let with = thread::scope(|scope| {
        let reader = scope.spawn(|| {
            let mut count = 0;
            loop {
                count += readouts
                    .history
                    .read(0, u64::MAX, 1, |_, t| {
                        assert_eq!(t.ticks, (t.sequence - 1) * SPAN);
                    })
                    .0;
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
    let result = readouts.history.read(0, 0, 200, |i, t| {
        assert_eq!(t.sequence, i as u64 + 1);
        assert_eq!(t.epoch, 0);
        assert_eq!(t.flags & history::BENCH, 0);
        assert_eq!(t.flags & 3, 3);
        assert!((t.rpm - 300.0).abs() < 1e-9);
        if i == 0 {
            let norm = t.accel.iter().map(|x| x * x).sum::<f64>().sqrt();
            assert!((norm - imu::GRAVITY).abs() < 1e-10);
        }
    });
    assert_eq!(result, (160, 0));
}
