// SPDX-License-Identifier: Apache-2.0
//! The worker's requests and replies over time.

use super::*;

#[test]
fn cleaning_load_tracks_floor_below_each_sweep() {
    let mut w = Worker::new();
    let model = description::s50()
        .motor_feedback
        .as_ref()
        .unwrap()
        .cleaning
        .unwrap();
    let flat = w.brush_contact(&model);
    assert!(flat.iter().all(|n| (0.5..1.5).contains(n)), "{flat:?}");
    w.dynamics.set_floor(Some(&[]));
    assert_eq!(w.brush_contact(&model), [0.; 2]);
    w.dynamics.set_floor(None);
    assert_eq!(w.brush_contact(&model), flat);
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
            let Reply::Step(s) = w.handle(Request::Step {
                supply_v: None,
                now,
                duty,
                brushes: [false; 2],
                fan: false,
            }) else {
                panic!()
            };
            log.push(format!("{:?}", s.events));
            if k % 4 == 1 {
                if let Reply::Imu(ImuSample { raw, accel, gyro }) = w.handle(Request::Imu) {
                    log.push(format!("{raw:?} {accel:?} {gyro:?}"));
                }
            }
            if let Reply::Observation {
                pose,
                z_roll_pitch,
                rays,
            } = w.handle(Request::Observe(now + (k * 7919) % SPAN))
            {
                log.push(format!("{pose:?} {z_roll_pitch:?} {rays:?}"));
            }
            if k % 50 == 0 {
                if let Reply::Snapshot(snap) = w.handle(Request::LidarFlushSnapshot(now + SPAN - 1))
                {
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

#[test]
fn tick_gives_the_physics_of_the_separate_requests_bit_for_bit() {
    let start = [3.4, 2.0, 0.0];
    let (mut one, mut six) = (in_room(start), in_room(start));
    let (mut a, mut b) = (Vec::new(), Vec::new());
    let (mut edges, mut rays, mut samples, mut presses) = (0, 0, 0, 0);
    for (n, (now, duty)) in instants(schedule, 3000).into_iter().enumerate() {
        let imu = n % 4 == 1;
        let Reply::Tick(r) = one.handle(Request::Tick {
            now,
            duty,
            brushes: [false; 2],
            fan: false,
            imu,
        }) else {
            panic!()
        };
        // The same, one request each.
        let boundary = six
            .span
            .as_ref()
            .map_or(true, |s| now >= s.path.start + SPAN);
        let events = if boundary {
            let Reply::Step(s) = six.handle(Request::Step {
                supply_v: None,
                now,
                duty,
                brushes: [false; 2],
                fan: false,
            }) else {
                panic!()
            };
            s.events
        } else {
            Vec::new()
        };
        let Reply::Observation {
            pose, rays: seen, ..
        } = six.handle(Request::Observe(now))
        else {
            panic!()
        };
        let sample = imu.then(|| {
            let Reply::Imu(sample) = six.handle(Request::Imu) else {
                panic!()
            };
            sample
        });
        let Reply::Snapshot(snap) = six.handle(Request::Snapshot) else {
            panic!()
        };
        let want = TickReply {
            captured: None,
            live: None,
            stimuli: Stimuli { events },
            imu: sample,
            pose: snap.pose,
            z: snap.z,
            roll: snap.roll,
            pitch: snap.pitch,
            scene_pose: pose,
            wheels: snap.wheels,
            pulses: snap.pulses,
            bumper: snap.bumper,
            cliff: snap.cliff,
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
    assert!(
        edges > 500 && rays > 700 && samples > 800 && presses > 100,
        "{edges} {rays} {samples} {presses}"
    );
    let first = a.iter().zip(&b).position(|(x, y)| x != y);
    assert_eq!(
        first,
        None,
        "{:?}\n{:?}",
        first.map(|i| &a[i]),
        first.map(|i| &b[i])
    );
    assert_eq!(a.len(), b.len());
    // Where the robot ended up is the same too, bit for bit.
    assert_eq!(format!("{:?}", one.body()), format!("{:?}", six.body()));
    let last = &a[a.len() - 1];
    assert!(last.contains("scene_pose: Some"), "{last}");
}

#[test]
fn tick_between_boundaries_only_observes_and_off_schedule_is_refused() {
    let mut w = in_room([2.0, 2.0, 0.0]);
    let Reply::Tick(first) = w.handle(Request::Tick {
        now: 0,
        duty: [0.5; 2],
        brushes: [false; 2],
        fan: false,
        imu: false,
    }) else {
        panic!()
    };
    assert!(first.imu.is_none());
    // Inside the span: no step, whatever duty is given.
    let before = w.path().to;
    let Reply::Tick(inside) = w.handle(Request::Tick {
        now: 72_000,
        duty: [-1.0; 2],
        brushes: [false; 2],
        fan: false,
        imu: true,
    }) else {
        panic!()
    };
    assert!(inside.stimuli.events.is_empty() && inside.imu.is_some());
    assert_eq!(w.path().to, before);
    let Reply::Tick(at_end) = w.handle(Request::Tick {
        now: SPAN,
        duty: [0.5; 2],
        brushes: [false; 2],
        fan: false,
        imu: false,
    }) else {
        panic!()
    };
    assert!(at_end.pose[0] > inside.pose[0]);
    // Skipping a boundary is the schedule error `Step` reports.
    let skipped = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        w.handle(Request::Tick {
            now: 3 * SPAN,
            duty: [0.5; 2],
            brushes: [false; 2],
            fan: false,
            imu: false,
        });
    }));
    assert!(skipped.is_err());
}

/// Cost of a control tick: the six separate requests against one
/// `Tick`, in the worker alone and through the channel pair. Run with
/// `cargo test --release -p sweepersim-engine --lib tick_cost -- --ignored --nocapture`.
#[test]
#[ignore]
fn tick_cost() {
    use std::time::Instant;
    let start = [3.4, 2.0, 0.0];
    let work = instants(schedule, 3000);
    let scan = || {
        lidar::Lidar::new(80, 80, 0.05, &room(80, 80), start, 0, [0.0; 3])
            .unwrap()
            .with_sensor(description::s50().scanner())
    };
    // Six requests: step at a boundary, flush, observe, IMU, snapshot, clear.
    let separate = |send: &mut dyn FnMut(Request) -> Reply| {
        for (n, (now, duty)) in work.iter().enumerate() {
            if *now % SPAN == 0 {
                send(Request::Step {
                    supply_v: None,
                    now: *now,
                    duty: *duty,
                    brushes: [false; 2],
                    fan: false,
                });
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
            send(Request::Tick {
                now: *now,
                duty: *duty,
                brushes: [false; 2],
                fan: false,
                imu: n % 4 == 1,
            });
        }
    };
    let requests = |flow: &dyn Fn(&mut dyn FnMut(Request) -> Reply)| {
        let mut count = 0;
        flow(&mut |r| {
            count += 1;
            {
                let _ = r;
                Reply::Ok
            }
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
            if batch {
                batched(&mut call)
            } else {
                separate(&mut call)
            }
            let direct = began.elapsed();
            // Through the thread: every request a hand-off.
            let handle = PhysicsHandle::new();
            handle.send(Request::LoadLidar(Box::new(scan())));
            let began = Instant::now();
            let mut call = |r| handle.send(r);
            if batch {
                batched(&mut call)
            } else {
                separate(&mut call)
            }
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
    w.handle(Request::Disturb(
        crate::physics::disturbances::Disturbance::Lift(true),
    ));
    steps(&mut w, &mut now, 800, [0.3, 0.3]);
    let s = *w.dynamics.state();
    assert_eq!(w.touch.wheel_drop, [true; 2]);
    assert!((s.axle[2] - LIFT_HEIGHT).abs() < 0.02, "{:?}", s.axle);
    assert!(
        s.attitude[0].abs() < 0.05 && s.attitude[1].abs() < 0.05,
        "{:?}",
        s.attitude
    );
    w.handle(Request::Disturb(
        crate::physics::disturbances::Disturbance::Place([2.0, 1.5, 1.0]),
    ));
    steps(&mut w, &mut now, 400, [0.0, 0.0]);
    let pose = w.lidar.as_ref().unwrap().to_scene(w.body().pose);
    assert!(
        (pose[0] - 2.0).hypot(pose[1] - 1.5) < 0.02 && (pose[2] - 1.0).abs() < 0.05,
        "{pose:?}"
    );
    assert_eq!(w.touch.wheel_drop, [false; 2]);
}

#[test]
fn simulated_sampling_has_no_drift() {
    let ticks: Vec<_> = (1..=4000)
        .filter(|&n| record_step(n))
        .map(|n| (n - 1) * SPAN)
        .collect();
    assert_eq!(ticks.len(), 600);
    for (i, t) in ticks.into_iter().enumerate() {
        let target = i as u64 * 1_200_000;
        assert!(t >= target && t < target + SPAN);
    }
}

// ── Request::Ahead ──

/// Two workers driving towards a wall with a viewer and a recording, as far as
/// the boundary `SPAN * 100`.
fn under_way() -> [Worker; 2] {
    std::array::from_fn(|_| {
        let mut w = in_room([3.4, 2.0, 0.0]);
        let readouts = std::sync::Arc::new(Readouts::default());
        start_viewer(&mut w, &readouts, false);
        w.handle(Request::Record);
        for k in 0..100 {
            step_at(&mut w, k * SPAN, DUTY);
        }
        w
    })
}

const DUTY: [f64; 2] = [0.8, 0.6];

fn ahead(duty: [f64; 2]) -> Request {
    Request::Ahead {
        duty,
        supply_v: Some(14.8),
    }
}

fn step_at(w: &mut Worker, now: u64, duty: [f64; 2]) -> String {
    let Reply::Step(mut s) = w.handle(Request::Step {
        supply_v: Some(14.8),
        now,
        duty,
        brushes: [true; 2],
        fan: true,
    }) else {
        panic!()
    };
    // A viewer numbers its run: the two workers are given different ones.
    if let Some(row) = &mut s.live {
        row.run = 0;
    }
    if let Some(captured) = &mut s.captured {
        (captured.live.run, captured.physics.run, captured.truth.run) = (0, 0, 0);
    }
    format!(
        "{:?} {:?} {:?} {:?} {:?}",
        s.events, s.winding_a, s.brush_contact, s.live, s.captured
    )
}

/// What the owner may ask while the span before `boundary` still runs.
fn asked(w: &mut Worker, boundary: u64) -> Vec<String> {
    let mut log = Vec::new();
    let imu = |w: &mut Worker, log: &mut Vec<String>| {
        let Reply::Imu(sample) = w.handle(Request::Imu) else {
            panic!()
        };
        log.push(format!("{sample:?}"));
    };
    imu(w, &mut log);
    w.handle(Request::SetTable {
        at: boundary - SPAN / 4,
        table: lidar::Table {
            driven: true,
            rpm: 300.0,
            start: None,
        },
    });
    let Reply::Observation {
        pose,
        z_roll_pitch,
        rays,
    } = w.handle(Request::Observe(boundary - SPAN / 8))
    else {
        panic!()
    };
    log.push(format!("{pose:?} {z_roll_pitch:?} {rays:?}"));
    let Reply::ContactUpdate(events) = w.handle(Request::ContactUpdate(boundary - SPAN / 16))
    else {
        panic!()
    };
    log.push(format!("{events:?}"));
    let Reply::Snapshot(snap) = w.handle(Request::LidarFlushSnapshot(boundary - 1)) else {
        panic!()
    };
    log.push(format!("{snap:?}"));
    imu(w, &mut log);
    log
}

#[test]
fn what_is_asked_after_the_duty_is_given_ahead_is_answered_as_before() {
    let [mut early, mut late] = under_way();
    let next = [0.5, -0.5];
    for k in 100..200 {
        let now = k * SPAN;
        early.handle(ahead(next));
        assert_eq!(asked(&mut early, now), asked(&mut late, now), "span {k}");
        assert_eq!(
            step_at(&mut early, now, next),
            step_at(&mut late, now, next),
            "span {k}"
        );
    }
}

#[test]
fn a_disturbance_after_the_duty_is_given_ahead_acts_from_the_span_after() {
    use crate::physics::disturbances::Disturbance;
    let [mut early, mut late] = under_way();
    let now = 100 * SPAN;
    early.handle(ahead(DUTY));
    early.handle(Request::Disturb(Disturbance::Lift(true)));
    let first = step_at(&mut early, now, DUTY);
    assert_eq!(first, step_at(&mut late, now, DUTY));
    late.handle(Request::Disturb(Disturbance::Lift(true)));
    for k in 101..140 {
        assert_eq!(
            step_at(&mut early, k * SPAN, DUTY),
            step_at(&mut late, k * SPAN, DUTY),
            "span {k}"
        );
    }
}
