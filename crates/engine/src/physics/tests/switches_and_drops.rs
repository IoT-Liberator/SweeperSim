// SPDX-License-Identifier: Apache-2.0
//! Bumper, wheel drop, scanner cap and floor sensors as the board is told of them.

use super::*;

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
    for (yaw, expected) in [
        (0.0, [true, true]),
        (0.45, [false, true]),
        (-0.45, [true, false]),
    ] {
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
        assert_eq!(
            snap.bumper,
            u8::from(expected[0]) | u8::from(expected[1]) << 1
        );
        assert!(snap.contact);
        for side in 0..2 {
            assert_eq!(
                snap.compression[side] >= 4.5,
                expected[side],
                "{:?}",
                snap.compression
            );
        }
    }
}

/// The K10+'s switches overlap around straight ahead: a wall met head-on
/// closes both, one met 20° to a side of the nose closes that side's only.
#[test]
fn the_k10_plus_clicks_left_right_or_both() {
    let model = description::Model::parse(include_str!("../../../../../robots/k10-plus/robot.sdf"))
        .unwrap();
    for (bearing, expected) in [
        (0.0, [true, true]),
        (20.0, [true, false]),
        (-20.0, [false, true]),
    ] {
        let mut w = Worker::with_model(&model);
        // The wall ahead is met at this bearing when the robot heads as far
        // to the other side of it.
        let scan = lidar::Lidar::new(
            80,
            80,
            0.05,
            &room(80, 80),
            [3.6, 2.0, -bearing * DEG],
            0,
            [0.0; 3],
        )
        .unwrap()
        .with_sensor(description::s50().scanner());
        w.handle(Request::LoadLidar(Box::new(scan)));
        let events = steps(&mut w, &mut 0, 1200, [0.5; 2]);
        let closings: Vec<(u64, usize)> = events
            .iter()
            .filter_map(|e| match e.signal {
                Signal::Bumper { side, closed: true } => Some((e.tick, side)),
                _ => None,
            })
            .collect();
        let first = closings.first().expect("the bumper closes").0;
        let at_first = [0, 1].map(|side| closings.contains(&(first, side)));
        assert_eq!(at_first, expected, "bearing {bearing}°: {closings:?}");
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
    assert_eq!(
        edges(Some(tick)),
        [left, cap].map(|signal| Event { tick, signal })
    );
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
        assert!(
            now < 100 * crate::tick::PER_MS,
            "no compression: {:?}",
            w.reading.cap
        );
    };
    w.flush(first);
    assert_eq!(w.snapshot().lds_cap, Some(false));
    w.flush(first + 1);
    assert_eq!(w.snapshot().lds_cap, Some(true));
    steps(&mut w, &mut now, 160, [0.; 2]);
    w.handle(Request::BoardRestarted { edge: None });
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
    let Reply::ContactUpdate(none) = w.handle(Request::ContactUpdate(5)) else {
        panic!()
    };
    // Only the wall-follow code, open floor all around, the board not yet told.
    assert_eq!(
        none,
        [Event {
            tick: 5,
            signal: Signal::Wall {
                level: 1023. / 4096.
            }
        }]
    );
    w.handle(Request::SetEdge(edge));
    let Reply::ContactUpdate(gone) = w.handle(Request::ContactUpdate(7)) else {
        panic!()
    };
    let floor = |sensor, missing| Event {
        tick: 7,
        signal: Signal::Floor { sensor, missing },
    };
    assert_eq!(gone, [floor(0, true), floor(1, true)]);
    let Reply::ContactUpdate(again) = w.handle(Request::ContactUpdate(8)) else {
        panic!()
    };
    assert!(again.is_empty());
    // The robot stays on the floor, and the levels hold over a step.
    let mut now = 0;
    let events = steps(&mut w, &mut now, 40, [0.0; 2]);
    assert!(
        events
            .iter()
            .all(|e| !matches!(e.signal, Signal::Floor { .. })),
        "{events:?}"
    );
    assert_eq!(w.snapshot().cliff, 0b11);
    w.handle(Request::SetEdge(None));
    let Reply::ContactUpdate(back) = w.handle(Request::ContactUpdate(now)) else {
        panic!()
    };
    assert_eq!(back.len(), 2);
    // Applied at that tick: pending there, in the levels just after.
    assert_eq!(w.snapshot().pending, back);
    let Reply::Snapshot(snap) = w.handle(Request::LidarFlushSnapshot(now + 1)) else {
        panic!()
    };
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
        if let Some(e) = events
            .iter()
            .find(|e| matches!(e.signal, Signal::Floor { .. }))
        {
            seen = Some((e.tick, w.path().at(e.tick).pose[0]));
            break;
        }
    }
    let (tick, axle) = seen.expect("the front sensors reach the pit");
    // In map coordinates the axle starts at x = 1.0 m.
    let ahead = 1.4 - (1.0 + axle);
    println!(
        "floor gone at tick {tick} with the axle {:.1} mm before the edge",
        ahead * 1e3
    );
    assert!((ahead - 0.155).abs() < 0.002, "{ahead}");
}

#[test]
fn a_restarted_board_is_told_every_input_again() {
    let (mut w, _) = head_on(0.0);
    let now = 1200 * SPAN;
    let events = w.step(now, [0.4; 2]);
    assert!(w.snapshot().bumper == 0b11);
    w.handle(Request::BoardRestarted { edge: None });
    assert!(w.snapshot().pending.is_empty() && w.snapshot().bumper == 0);
    let Reply::ContactUpdate(again) = w.handle(Request::ContactUpdate(now + 5)) else {
        panic!()
    };
    let switch = |side| Event {
        tick: now + 5,
        signal: Signal::Bumper { side, closed: true },
    };
    let wall = Event {
        tick: now + 5,
        signal: Signal::Wall {
            level: 1023. / 4096.,
        },
    };
    assert_eq!(again, [switch(0), switch(1), wall], "{events:?}");
    // The robot did not move with the board, and the schedule goes on.
    let before = w.path().to;
    w.step(now + SPAN, [0.0; 2]);
    assert_eq!(w.path().from, before);
}

/// Wheel speed backwards after the switch of a K10+ closes, m/s against ms:
/// the medians of 530 bumps of one real robot. Its wheels change sign 89 ms
/// after the press, 31 to the command and 58 until they follow it.
const BACKING: [(f64, f64); 8] = [
    (89., 0.),
    (109., -0.032),
    (129., -0.043),
    (149., -0.060),
    (169., -0.074),
    (189., -0.086),
    (209., -0.097),
    (229., -0.106),
];

/// The K10+ drives into a wall heading `yaw` off straight at it, pushes on as
/// the recorded one does and backs off at its speeds. For each switch that
/// closes: how long it stays closed, ms.
fn k10_plus_press(yaw: f64) -> Vec<f64> {
    let model = description::Model::parse(include_str!("../../../../../robots/k10-plus/robot.sdf"))
        .unwrap();
    let mut w = Worker::with_model(&model);
    let scan = lidar::Lidar::new(80, 80, 0.05, &room(80, 80), [3.6, 2.0, yaw], 0, [0.0; 3])
        .unwrap()
        .with_sensor(description::s50().scanner());
    w.handle(Request::LoadLidar(Box::new(scan)));
    let (mut integ, mut events, mut pressed, mut reversed) = ([0.0; 2], Vec::new(), None, None);
    for k in 0..1600 {
        let now = k * SPAN;
        let since = pressed.map(|p| (now as f64 - p as f64) / 72_000.0);
        let rim = [0, 1].map(|i| w.dynamics.state().wheels[i].speed * w.fit.wheel[i]);
        let target = match since {
            Some(t) if t >= BACKING[0].0 => {
                if reversed.is_none() {
                    // Held against the wall until here: start afresh.
                    integ = [0.0; 2];
                    reversed = Some(t);
                }
                let i = BACKING
                    .iter()
                    .position(|&(at, _)| t < at)
                    .unwrap_or(BACKING.len() - 1);
                // The loop follows some 10 ms late.
                let ((t0, v0), (t1, v1)) = (BACKING[i - 1], BACKING[i]);
                let t = if i < BACKING.len() - 1 { t + 10.0 } else { t };
                (v0 + (v1 - v0) * (t - t0) / (t1 - t0)).max(BACKING[BACKING.len() - 1].1)
            }
            _ => 0.085,
        };
        // A stiff loop: the wheels do as the recorded ones did.
        let duty = std::array::from_fn(|i| {
            integ[i] = (integ[i] + 0.3 * (target - rim[i])).clamp(-1.0, 1.0);
            (integ[i] + 6.0 * (target - rim[i])).clamp(-1.0, 1.0)
        });
        let step = w.step(now, duty);
        pressed = pressed.or(step
            .iter()
            .find(|e| matches!(e.signal, Signal::Bumper { closed: true, .. }))
            .map(|e| e.tick));
        events.extend(step);
    }
    assert!(reversed.is_some(), "the robot backs off");
    (0..2)
        .filter_map(|side| {
            let changes = channel(&events, |s| match *s {
                Signal::Bumper { side: k, closed } if k == side => Some(closed),
                _ => None,
            });
            let &(down, _) = changes.first()?;
            let &(up, closed) = changes.get(1).expect("the switch opens again");
            assert!(!closed);
            Some((up - down) as f64 / 72_000.0)
        })
        .collect()
}

/// The real robot's switch stays closed 188 ms head on; half of its bumps lie
/// within 167 to 201 ms.
#[test]
fn the_k10_plus_switch_stays_closed_while_the_robot_backs_off() {
    let front = k10_plus_press(0.0);
    println!("head on {front:.0?} ms");
    assert_eq!(front.len(), 2);
    assert!(
        front.iter().all(|ms| (167.0..=201.0).contains(ms)),
        "{front:?}"
    );
}

/// Without `sim:release_displacement` a switch is closed exactly while the
/// shell is at or past the trigger.
#[test]
fn without_a_release_figure_the_switches_open_where_they_close() {
    let mut w = Worker::new();
    assert_eq!(w.fit.bumper_release, w.fit.bumper_trigger);
    let scan = lidar::Lidar::new(80, 80, 0.05, &room(80, 80), [3.6, 2.0, 0.3], 0, [0.0; 3])
        .unwrap()
        .with_sensor(description::s50().scanner());
    w.handle(Request::LoadLidar(Box::new(scan)));
    let (mut now, mut clicks) = (0, 0);
    for (spans, duty) in [(900, 0.4), (200, -0.3), (400, 0.4)] {
        for _ in 0..spans {
            steps(&mut w, &mut now, 1, [duty; 2]);
            assert_eq!(w.reading.clicked, w.reading.bumper >= w.fit.bumper_trigger);
            clicks += u32::from(w.reading.clicked);
        }
    }
    assert!(clicks > 0);
}
