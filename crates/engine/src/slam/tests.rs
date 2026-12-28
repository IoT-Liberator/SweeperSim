// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{sensors::lidar::{Lidar, Placement, Table}, description, slam::record};
use std::collections::BTreeMap;

const START: u64 = 120 * MS;
const STEP: u64 = AP_HZ / 50;
const RES: f64 = 0.1;
type Event = (u64, Input<'static>);

fn geometry() -> Geometry {
    Geometry {
        sensor: Sensor {
            lens: [0.02, 0.12],
            sector_time: 0.000512,
            range_min: 0.15,
            ..Sensor::REFERENCE
        },
        scanner_y: 0.012,
        track: 0.24,
        metres_per_count: [0.00084; 2],
        max_wheel_m_s: [0.55; 2],
        timing: Timing::Table,
    }
}

struct Floor {
    w: usize,
    h: usize,
    grid: String,
}

impl Floor {
    fn new(w: usize, h: usize, free: impl Fn(usize, usize) -> bool) -> Self {
        let grid = (0..w * h)
            .map(|i| if free(i % w, i / w) { '.' } else { '#' })
            .collect();
        Self { w, h, grid }
    }

    fn rectangle() -> Self {
        Self::new(60, 46, |x, y| x > 0 && x < 59 && y > 0 && y < 45)
    }

    fn hall() -> Self {
        Self::new(84, 74, |x, y| {
            ((1..25).contains(&x) && (1..65).contains(&y))
                || ((1..78).contains(&x) && (1..24).contains(&y))
        })
    }

    fn similar_rooms() -> Self {
        Self::new(82, 39, |x, y| {
            (1..81).contains(&x) && (1..38).contains(&y) && (x != 41 || (17..22).contains(&y))
        })
    }

    fn scanner(&self, g: Geometry, start: Pose) -> Lidar {
        Lidar::new(
            self.w,
            self.h,
            RES,
            &self.grid,
            [0.0; 3],
            START * 3,
            [start.x, start.y, start.yaw],
        )
        .unwrap()
        .with_sensor(g.sensor)
    }
}

fn placement(p: Pose, g: Geometry) -> Placement {
    let [x, y] = p.point([g.sensor.forward, g.scanner_y]);
    Placement {
        axle: [p.x, p.y, p.yaw],
        scanner: [x, y, p.yaw],
        ..Placement::default()
    }
}

fn wire(packet: Packet) -> [u8; 22] {
    let mut raw = [0; 22];
    raw[0] = 0xfa;
    raw[1] = 0xa0 + packet.slot;
    raw[2..4].copy_from_slice(&packet.speed_q6.to_le_bytes());
    for (i, s) in packet.samples.iter().enumerate() {
        let at = 4 + 4 * i;
        let distance = s.distance_mm | (u16::from(s.flags) << 14);
        raw[at..at + 2].copy_from_slice(&distance.to_le_bytes());
        raw[at + 2..at + 4].copy_from_slice(&s.strength.to_le_bytes());
    }
    let sum = raw[..20].chunks_exact(2).fold(0_u32, |s, v| {
        2 * s + u32::from(u16::from_le_bytes([v[0], v[1]]))
    });
    let check = (((sum & 32767) + (sum >> 15)) & 32767) as u16;
    raw[20..22].copy_from_slice(&check.to_le_bytes());
    raw
}

fn packet_events(
    floor: &Floor,
    g: Geometry,
    speeds: &[u16],
    at: impl Fn(u64) -> Pose,
    edit: impl Fn(usize, &mut Packet) -> bool,
) -> (u64, Vec<Event>) {
    let mut lidar = floor.scanner(g, at(START));
    let mut events = Vec::new();
    let mut end = START;
    for (turn, &rpm) in speeds.iter().enumerate() {
        lidar.set_table(Table {
            driven: true,
            rpm: f64::from(rpm),
            start: None,
        });
        end += 60 * AP_HZ / u64::from(rpm);
        lidar.advance(end * 3, |tick| placement(at((tick + 1) / 3), g));
        let (_, rays) = lidar.take_delta();
        assert_eq!(rays.len(), 360, "one physical turn at {rpm} rpm");
        for four in rays.chunks_exact(4) {
            let slot = (four[0].bin / 4) as u8;
            let mut packet = Packet {
                slot,
                speed_q6: rpm * 64,
                samples: std::array::from_fn(|i| {
                    let d = (four[i].distance * 1000.0).round_ties_even() as u16;
                    Sample {
                        distance_mm: d,
                        strength: if d == 0 { 0 } else { 120 },
                        flags: if d == 0 { 2 } else { 0 },
                    }
                }),
            };
            if edit(turn, &mut packet) {
                let tick = (four[3].tick + 1) / 3 + Config::default().latency_ticks;
                let jitter = u64::from(slot % 3) * 2400;
                events.push((
                    tick + jitter,
                    Input::Lds(Packet::decode(&wire(packet)).unwrap()),
                ));
            }
        }
    }
    (end, events)
}

fn add_motion(events: &mut Vec<Event>, end: u64, mut report: impl FnMut(u64) -> Motion) {
    for tick in (0..=end + 2 * STEP).step_by(STEP as usize) {
        let jitter = (tick / STEP % 3) * 3000;
        events.push((tick + jitter, Input::Motion(report(tick))));
    }
    events.sort_by_key(|e| e.0);
}

fn stopped(tick: u64) -> Motion {
    Motion {
        wheels: [0; 2],
        gyro_z: 0.019,
        mcu_ms: tick / MS,
    }
}

fn run(g: Geometry, config: Config, events: &[Event], chunk: usize) -> Matcher {
    let mut matcher = Matcher::new(g, config).unwrap();
    matcher.enable_diagnostics();
    let mut previous = None;
    for block in events.chunks(chunk) {
        for &(tick, event) in block {
            if let Some(old) = previous.filter(|&t| t != tick) {
                matcher.advance_to(old);
                while let Some(deadline) = matcher.next_deadline().filter(|&t| t < tick) {
                    matcher.advance_to(deadline);
                }
            }
            matcher.push(tick, event).unwrap();
            previous = Some(tick);
        }
    }
    matcher.advance_to(previous.unwrap());
    matcher
}

fn reference_pose() -> Pose {
    Pose {
        x: 2.1,
        y: 1.55,
        yaw: 0.15,
    }
}

#[test]
fn directional_deskew_with_offset_lens_packet_gaps_and_variable_speed() {
    let g = geometry();
    let floor = Floor::rectangle();
    let start = reference_pose();
    let moving = 520 * MS;
    let v = 0.23;
    let yaw_rate = 0.85;
    let time = |t: u64| t.saturating_sub(moving) as f64 / AP_HZ as f64;
    let at = |t| start.compose(Pose::arc(v * time(t), yaw_rate * time(t)));
    let (end, mut events) = packet_events(
        &floor,
        g,
        &[300, 240, 375, 300, 375, 240, 300],
        at,
        |_, p| p.slot % 11 != 7,
    );
    add_motion(&mut events, end, |tick| {
        let t = time(tick);
        let rates = [v - yaw_rate * g.track / 2.0, v + yaw_rate * g.track / 2.0];
        let counts = std::array::from_fn(|i| {
            (rates[i] * t * (1.01 - i as f64 * 0.02) / g.metres_per_count[i]).round() as i32
        });
        Motion {
            wheels: counts,
            gyro_z: 0.019 + if t > 0.0 { yaw_rate - 0.007 * t } else { 0.0 },
            mcu_ms: tick / MS,
        }
    });
    let mut m = run(g, Config::default(), &events, 37);
    let distance = |p: [f64; 2]| {
        [p[0] - 0.1, p[0] - 5.9, p[1] - 0.1, p[1] - 4.5]
            .into_iter()
            .map(f64::abs)
            .fold(f64::INFINITY, f64::min)
    };
    let (mut deskew, mut rigid) = (Vec::new(), Vec::new());
    while let Some(turn) = m.next_turn() {
        if turn.tick <= moving + AP_HZ / 4 {
            continue;
        }
        assert!((60..90).contains(&turn.slots));
        let pose = at(turn.tick);
        for r in turn.rays {
            deskew.push(distance(pose.point(r.hit)));
            rigid.push(distance(pose.point(r.local_hit)));
        }
    }
    deskew.sort_by(f64::total_cmp);
    rigid.sort_by(f64::total_cmp);
    assert!(deskew.len() > 800);
    let p95 = deskew.len() * 95 / 100;
    eprintln!(
        "synthetic moving-room p95 deskew={:.4} m rigid={:.4} m",
        deskew[p95], rigid[p95]
    );
    assert!(deskew[p95] < 0.018 && rigid[p95] > 0.07);
    let est = m.estimate();
    let when = est.tick.unwrap();
    let truth = start.inverse().compose(at(when));
    eprintln!(
        "synthetic pose error={:.4} m / {:.3} deg",
        (est.pose.x - truth.x).hypot(est.pose.y - truth.y),
        wrap(est.pose.yaw - truth.yaw).abs().to_degrees()
    );
    assert!(est.valid);
    assert!((est.pose.x - truth.x).hypot(est.pose.y - truth.y) < 0.025);
    assert!(wrap(est.pose.yaw - truth.yaw).abs() < 0.5_f64.to_radians());
}

#[test]
fn slow_pure_turn_does_not_calibrate_away_the_gyro() {
    let g = geometry();
    for rate_deg in [0.05_f64, 0.1, 0.2, 0.35, 0.45, 0.6] {
        let rate = rate_deg.to_radians();
        let start = reference_pose();
        let turn_start = AP_HZ;
        let time = |tick: u64| tick.saturating_sub(turn_start) as f64 / AP_HZ as f64;
        let (end, mut events) = packet_events(
            &Floor::rectangle(),
            g,
            &[300; 56],
            |tick| start.compose(Pose::arc(0.0, time(tick) * rate)),
            |_, _| true,
        );
        add_motion(&mut events, end, |tick| {
            let count = (time(tick) * rate * g.track / 2.0 / g.metres_per_count[0]).round() as i32;
            Motion {
                wheels: [-count, count],
                gyro_z: 0.019 + if tick > turn_start { rate } else { 0.0 },
                mcu_ms: tick / MS,
            }
        });
        let before = run(
            g,
            Config::default(),
            &events[..events.partition_point(|e| e.0 <= turn_start)],
            37,
        );
        let m = run(g, Config::default(), &events, 37);
        let (tick, pose, bias, _) = m.odometry().unwrap();
        let (start_tick, start_pose, initial_bias, _) = before.odometry().unwrap();
        assert!((initial_bias - 0.019).abs() < 0.00025);
        assert!(
            (bias - 0.019).abs() < 0.00025,
            "{rate_deg} deg/s: bias {bias}"
        );
        if rate_deg >= 0.1 {
            let turn = wrap(pose.yaw - start_pose.yaw).to_degrees();
            assert!(
                (turn - (time(tick) - time(start_tick)) * rate_deg).abs() < 0.12,
                "{rate_deg} deg/s: integrated {turn} deg"
            );
        }
    }
}

#[test]
fn model_capabilities_and_ap_only_types() {
    for (id, expected) in [
        ("roborock_s50", State::Waiting),
        ("roborock_s6_pure", State::Waiting),
        ("xiaomi_mijia_g1_mjstg1", State::Unavailable),
    ] {
        let model = description::resolve_value(id).unwrap();
        let header: BTreeMap<_, _> = record::header_for(&model.robot, id, "synthetic")
            .into_iter()
            .flatten()
            .collect();
        let g = recorded_geometry(&header).unwrap();
        assert_eq!(
            Matcher::new(g, Config::default()).unwrap().capability(),
            expected
        );
    }
    // Exhaustive patterns make accidental additions to the AP input surface
    // fail to compile, including a truth event or simulator sample timestamps.
    fn exhaust(event: Input<'_>) {
        match event {
            Input::Lds(Packet {
                slot: _,
                speed_q6: _,
                samples,
            }) => {
                for Sample {
                    distance_mm: _,
                    strength: _,
                    flags: _,
                } in samples
                {}
            }
            Input::Motion(Motion {
                wheels: _,
                gyro_z: _,
                mcu_ms: _,
            }) => (),
            Input::Event {
                kind: _,
                payload: _,
            }
            | Input::Bumper(_) => (),
        }
    }
    exhaust(Input::Motion(stopped(0)));
}

#[test]
fn grid_exact_corner_and_hit_priority() {
    let ray = |hit| Ray {
        bin: 0,
        delivery_tick: 0,
        local_hit: hit,
        origin: [0.025, 0.025],
        hit,
    };
    let mut grid = Grid::default();
    let diag = ray([0.125, 0.125]);
    for _ in 0..2 {
        grid.insert(Pose::default(), &[diag, diag]);
    }
    let i = |x: usize, y: usize| (512 + y) * SIZE + 512 + x;
    let g = grid.view();
    assert_eq!(g.revision, 2);
    assert_eq!(g.classes[i(0, 0)], 255);
    assert_eq!(g.classes[i(1, 1)], 255);
    assert_eq!(g.classes[i(2, 2)], 1);
    assert_eq!(g.classes[i(1, 0)], 0);
    assert_eq!(g.classes[i(0, 1)], 0);
    let mut grid = Grid::default();
    grid.insert(Pose::default(), &[diag, ray([0.075, 0.075])]);
    assert_eq!(grid.view().classes[i(1, 1)], 1);
    assert_eq!(grid.view().boundary_hits, 0);
}

#[test]
fn similar_rooms_still_and_restart_across_chunking() {
    let g = geometry();
    let floor = Floor::similar_rooms();
    let (end, mut events) = packet_events(
        &floor,
        g,
        &[300; 12],
        |_| reference_pose(),
        |turn, p| !(4..8).contains(&turn) && p.slot % 13 != 6,
    );
    add_motion(&mut events, end, stopped);
    let a = run(g, Config::default(), &events, 1);
    let b = run(g, Config::default(), &events, 79);
    assert_eq!(a.capability(), State::Waiting);
    assert_eq!(a.estimate().state, State::Tracking);
    assert_eq!(a.grid().classes, b.grid().classes);
    assert_eq!(a.grid().revision, 1);
    assert_eq!(a.estimate().pose, b.estimate().pose);
    assert_eq!(a.reports.len(), 8);
    assert!(a.reports.iter().skip(1).all(|r| r.outcome == "matched"));
    assert_eq!(a.path().len(), 1);
}

#[test]
fn motion_count_wrap_reset_and_contact_freeze() {
    let g = geometry();
    let mut odom = Odometry::default();
    odom.push(
        0,
        Motion {
            wheels: [i32::MAX - 2; 2],
            gyro_z: 0.0,
            mcu_ms: 0,
        },
        g,
    );
    odom.push(
        STEP,
        Motion {
            wheels: [i32::MIN + 2; 2],
            gyro_z: 0.0,
            mcu_ms: 20,
        },
        g,
    );
    assert!((odom.latest().unwrap().1.x - 0.0042).abs() < 1e-12);
    odom.bumper(STEP, true);
    odom.push(
        2 * STEP,
        Motion {
            wheels: [i32::MIN + 3, i32::MIN + 14],
            gyro_z: 0.0,
            mcu_ms: 40,
        },
        g,
    );
    odom.bumper(2 * STEP, false);
    assert!(odom.slip_between(STEP, 2 * STEP));
    assert!(odom.latest().unwrap().1.yaw.abs() < 1e-12);
    let pose_before_reset = odom.latest().unwrap().1;
    odom.push(
        3 * STEP,
        Motion {
            wheels: [0; 2],
            gyro_z: 0.0,
            mcu_ms: 3,
        },
        g,
    );
    assert!(odom.at(2 * STEP + 1).is_none());
    assert_ne!(odom.at(2 * STEP).unwrap().1, odom.at(3 * STEP).unwrap().1);
    assert_eq!(odom.latest().unwrap().1, pose_before_reset);
    let extent = odom.distance(3 * STEP).unwrap();
    assert!((extent.unknown[0] - 0.02 * g.max_wheel_m_s[0]).abs() < 1e-12);
    assert!(
        (extent.unknown[1] - 0.02 * g.max_wheel_m_s.iter().sum::<f64>() / g.track).abs() < 1e-12
    );
}

#[test]
fn false_seed_stays_frozen_when_real_scan_does_not_confirm_it() {
    let g = geometry();
    let (end, mut events) = packet_events(
        &Floor::hall(),
        g,
        &[300; 9],
        |_| reference_pose(),
        |turn, p| {
            if turn == 0 {
                p.samples.fill(Sample {
                    distance_mm: 700,
                    strength: 120,
                    flags: 0,
                });
            }
            true
        },
    );
    add_motion(&mut events, end, stopped);
    let m = run(g, Config::default(), &events, 21);
    assert_eq!(m.grid().revision, 1);
    assert_eq!(m.estimate().state, State::Lost);
    assert!(m.reports.iter().skip(1).all(|r| r.outcome == "rejected"));
    assert!(m.path().is_empty());
    assert!(m
        .reports
        .iter()
        .skip(1)
        .all(|r| r.estimate.reason == "low_support"));
    let (end, mut control) = packet_events(
        &Floor::hall(),
        g,
        &[300; 9],
        |_| reference_pose(),
        |_, _| true,
    );
    add_motion(&mut control, end, stopped);
    let healthy = run(g, Config::default(), &control, 21);
    assert_eq!(healthy.estimate().state, State::Tracking);
    assert!(healthy
        .reports
        .iter()
        .skip(1)
        .all(|r| r.outcome == "matched"));
}

#[test]
fn delayed_prior_tail_cannot_close_a_new_turn() {
    let mut a = Assembler::default();
    let revolution = AP_HZ / 5;
    let slot_ticks = revolution / 90;
    let p = |slot, tick| TimedPacket {
        tick,
        packet: Packet {
            slot,
            speed_q6: 19200,
            samples: [Sample::default(); 4],
        },
    };
    for slot in 0..90 {
        a.push(
            p(slot, u64::from(slot) * slot_ticks),
            revolution,
            revolution,
        );
    }
    a.push(p(0, revolution), revolution, revolution);
    a.push(p(89, revolution + slot_ticks / 2), revolution, revolution);
    a.push(
        p(0, revolution + slot_ticks / 2 + 1),
        revolution,
        revolution,
    );
    for slot in 1..90 {
        a.push(
            p(slot, revolution + u64::from(slot) * slot_ticks),
            revolution,
            revolution,
        );
    }
    assert_eq!(a.pending.len(), 2);
    assert_eq!(a.pending[1].len(), 90);
    for (i, p) in a.pending[1].iter().enumerate() {
        assert_eq!(usize::from(p.packet.slot), i);
    }
}

#[test]
fn contour_ridge_preserves_prediction_only_in_the_weak_direction() {
    for degrees in [0.0_f64, 22.5, 45.0, 67.5] {
        let (sin, cos) = degrees.to_radians().sin_cos();
        let rotate = |x, y| [cos * x - sin * y, sin * x + cos * y];
        let mut grid = Grid::default();
        let mut points = Vec::new();
        let mut map_rays = Vec::new();
        for i in -240..=240 {
            let x = f64::from(i) * 0.02 + 0.025;
            for y in [-0.975, 1.025] {
                let hit = rotate(x, y);
                let r = Ray {
                    bin: 0,
                    delivery_tick: 0,
                    local_hit: hit,
                    origin: [0.0; 2],
                    hit,
                };
                if (-160..=160).contains(&i) {
                    points.push(r);
                }
                map_rays.push(r);
            }
        }
        grid.insert(Pose::default(), &map_rays);
        points.sort_by(|a, b| {
            a.hit[1]
                .atan2(a.hit[0])
                .total_cmp(&b.hit[1].atan2(b.hit[0]))
        });
        let mut field = Field::new();
        let [x, y] = rotate(0.02, 0.06);
        let predicted = Pose {
            x,
            y,
            yaw: 1.5_f64.to_radians(),
        };
        field.prepare(&grid, predicted, 5.0);
        let win = Window {
            xy: 120,
            yaw: 16,
            wide: false,
        };
        let strict = search::find(&field, predicted, &points, win, true);
        let partial = search::find(&field, predicted, &points, win, false);
        let [dx, dy, da] = partial
            .delta
            .unwrap_or_else(|| panic!("{degrees}: {} {:?}", partial.reason, partial.quality));
        assert!(strict.delta.is_none(), "{degrees}: {:?}", strict.quality);
        assert_eq!(partial.quality.xy_axes, 1, "{degrees}");
        assert!((dx * cos + dy * sin).abs() < 0.004, "{degrees}: {dx}, {dy}");
        assert!(
            (0.06 - dx * sin + dy * cos).abs() < 0.025,
            "{degrees}: {dx}, {dy}"
        );
        assert!(
            (predicted.yaw + da).abs().to_degrees() < 0.7,
            "{degrees}: {da}"
        );
    }
}

#[test]
fn distinct_repeated_walls_keep_a_rival_peak() {
    let mut grid = Grid::default();
    let mut scan = Vec::new();
    let mut map_rays = Vec::new();
    for i in -28..=28 {
        let y = f64::from(i) * CELL + 0.025;
        let r = Ray {
            bin: 0,
            delivery_tick: 0,
            origin: [0.025, 0.025],
            local_hit: [1.025, y],
            hit: [1.025, y],
        };
        scan.push(r);
        for dx in [-0.1, 0.1] {
            map_rays.push(Ray {
                hit: [r.hit[0] + dx, y],
                ..r
            });
        }
    }
    grid.insert(Pose::default(), &map_rays);
    let mut field = Field::new();
    let pose = Pose::default();
    field.prepare(&grid, pose, 4.0);
    for strict in [false, true] {
        let ambiguous = search::find(
            &field,
            pose,
            &scan,
            Window {
                xy: 120,
                yaw: 16,
                wide: false,
            },
            strict,
        );
        assert!(ambiguous.delta.is_none());
        assert_eq!(ambiguous.reason, "rival", "{:?}", ambiguous.quality);
    }
}

#[test]
fn l_hall_recovers_a_bounded_prediction_offset_and_freezes_at_contact() {
    let g = geometry();
    let hall = Floor::hall();
    let initial = Pose {
        x: 1.55,
        y: 1.55,
        yaw: 0.0,
    };
    let (end, mut events) = packet_events(&hall, g, &[300; 5], |_| initial, |_, _| true);
    add_motion(&mut events, end, |tick| Motion {
        gyro_z: 0.0,
        ..stopped(tick)
    });
    let mut m = run(g, Config::default(), &events, 40);
    let turn = m.next_turn().unwrap();
    let predicted = Pose {
        x: 0.06,
        y: -0.035,
        yaw: 0.75_f64.to_radians(),
    };
    let t = &mut m.tracking;
    t.field.prepare(&t.grid, predicted, 6.2);
    let found = search::find(
        &t.field,
        predicted,
        &turn.rays,
        Window {
            xy: 120,
            yaw: 16,
            wide: false,
        },
        false,
    );
    let [dx, dy, da] = found
        .delta
        .unwrap_or_else(|| panic!("{} {:?}", found.reason, found.quality));
    let residual = (predicted.x + dx).hypot(predicted.y + dy);
    eprintln!(
        "synthetic hall position residual={residual:.4} m yaw={:.3} deg",
        (predicted.yaw + da).to_degrees()
    );
    assert!(residual < 0.03);
    assert!((predicted.yaw + da).abs() < 0.8_f64.to_radians());

    let moving = 520 * MS;
    let travelled = |tick: u64| 0.24 * tick.saturating_sub(moving) as f64 / AP_HZ as f64;
    let at = |tick| Pose {
        x: initial.x + travelled(tick),
        ..initial
    };
    let (end, mut events) = packet_events(&hall, g, &[300; 10], at, |_, _| true);
    add_motion(&mut events, end, |tick| {
        let count = (travelled(tick) / g.metres_per_count[0]).round() as i32;
        Motion {
            wheels: [count; 2],
            gyro_z: 0.0,
            mcu_ms: tick / MS,
        }
    });
    let baseline = run(g, Config::default(), &events, 37);
    events.push((moving, Input::Bumper(true)));
    events.sort_by_key(|r| r.0);
    let contact = run(g, Config::default(), &events, 37);
    assert_eq!(contact.grid().revision, 1);
    assert!(baseline.grid().revision > 1);
    assert!(contact
        .reports
        .iter()
        .any(|r| r.slip && r.outcome == "matched"));
}

#[test]
fn wheel_spin_flags_a_gyro_only_interval_without_bumper() {
    let mut motion = Odometry::default();
    let g = geometry();
    motion.push(
        0,
        Motion {
            wheels: [0; 2],
            gyro_z: 0.0,
            mcu_ms: 0,
        },
        g,
    );
    motion.push(
        STEP,
        Motion {
            wheels: [-10, 10],
            gyro_z: 0.0,
            mcu_ms: 20,
        },
        g,
    );
    assert!(motion.slip_between(0, STEP));
    assert_eq!(motion.latest().unwrap().1.yaw, 0.0);
}

#[test]
fn nominal_timing_uses_nominal_optics_and_filters_flagged_returns() {
    let g = Geometry {
        timing: Timing::Nominal,
        ..geometry()
    };
    let pose = reference_pose();
    let (end, mut events) = packet_events(
        &Floor::rectangle(),
        g,
        &[300; 2],
        |_| pose,
        |_, packet| {
            packet.speed_q6 = 205 * 64;
            if packet.slot % 11 == 0 {
                packet.samples[0].flags = 1;
            }
            true
        },
    );
    add_motion(&mut events, end, |tick| Motion {
        gyro_z: 0.0,
        ..stopped(tick)
    });
    let mut run = run(g, Config::default(), &events, 9);
    let first = run.next_turn().unwrap();
    assert_eq!(first.rays.len(), 351);
    for ray in first.rays {
        let [x, y] = pose.point(ray.hit);
        let distance = [x - 0.1, x - 5.9, y - 0.1, y - 4.5]
            .into_iter()
            .map(f64::abs)
            .fold(f64::INFINITY, f64::min);
        assert!(distance < 0.0006);
    }
}

#[test]
fn one_second_motion_gap_recovers_without_writing_before_acceptance() {
    let g = geometry();
    let start = Pose {
        x: 1.2,
        y: 1.25,
        yaw: 0.4,
    };
    let travel =
        |tick: u64| 0.30 * (tick.saturating_sub(600 * MS).min(AP_HZ) as f64 / AP_HZ as f64);
    let at = |tick| start.compose(Pose::arc(travel(tick), 0.0));
    let (end, mut events) = packet_events(&Floor::hall(), g, &[300; 14], at, |_, _| true);
    add_motion(&mut events, end, |tick| Motion {
        wheels: [(travel(tick) / g.metres_per_count[0]).round() as i32; 2],
        gyro_z: 0.0,
        mcu_ms: tick / MS,
    });
    events.retain(|(tick, event)| {
        !(600 * MS < *tick && *tick < 1600 * MS && matches!(event, Input::Motion(_)))
    });
    let before = run(
        g,
        Config::default(),
        &events[..events.partition_point(|e| e.0 <= 600 * MS)],
        37,
    );
    let during = run(
        g,
        Config::default(),
        &events[..events.partition_point(|e| e.0 <= 1650 * MS)],
        37,
    );
    let after = run(g, Config::default(), &events, 37);
    assert_eq!(during.estimate().state, State::Lost);
    assert_eq!(
        during.tracking.last_insert.unwrap().tick,
        before.tracking.last_insert.unwrap().tick
    );
    assert_eq!(before.grid().classes, during.grid().classes);
    assert_eq!(before.grid().revision, during.grid().revision);
    assert_eq!(
        after.estimate().state,
        State::Tracking,
        "{:?}",
        after
            .reports
            .iter()
            .map(|r| (r.estimate.reason, r.estimate.quality))
            .collect::<Vec<_>>()
    );
    let recovered = after
        .reports
        .iter()
        .find(|r| r.reference > 1600 * MS && r.outcome == "matched")
        .unwrap();
    assert!(recovered.estimate.quality.window_xy_m >= 0.30);
    let truth = start.inverse().compose(at(after.estimate().tick.unwrap()));
    assert!((after.estimate().pose.x - truth.x).hypot(after.estimate().pose.y - truth.y) < 0.06);
}

#[test]
fn co_delivered_motion_preserves_all_counts_and_interpolation() {
    let g = geometry();
    let mut odom = Odometry::default();
    for (tick, mcu_ms, count) in [(0, 0, 0), (2 * STEP, 20, 5), (2 * STEP, 40, 10)] {
        odom.push(
            tick,
            Motion {
                wheels: [count; 2],
                gyro_z: 0.0,
                mcu_ms,
            },
            g,
        );
    }
    assert!((odom.at(2 * STEP).unwrap().0.x - 0.0084).abs() < 1e-12);
    assert!((odom.at(STEP).unwrap().0.x - 0.0042).abs() < 1e-12);
    let before_reset = odom.at(2 * STEP).unwrap().0;
    odom.push(
        2 * STEP,
        Motion {
            wheels: [0; 2],
            gyro_z: 0.0,
            mcu_ms: 0,
        },
        g,
    );
    assert_eq!(odom.at(2 * STEP).unwrap().0, before_reset);
    assert!(odom.at(STEP).is_none());
    assert!(
        (odom.distance(2 * STEP).unwrap().unknown[0] - 0.04 * g.max_wheel_m_s[0]).abs() < 1e-12
    );
}

#[test]
fn unusable_packets_during_spin_up_and_down_are_recoverable() {
    let g = geometry();
    let (end, mut events) = packet_events(
        &Floor::rectangle(),
        g,
        &[300; 6],
        |_| reference_pose(),
        |turn, p| {
            if (turn == 0 && p.slot < 10) || (turn == 5 && p.slot > 79) {
                p.speed_q6 = 0;
            }
            true
        },
    );
    add_motion(&mut events, end, stopped);
    let m = run(g, Config::default(), &events, 31);
    assert_eq!(m.estimate().state, State::Tracking);
    assert!(m.reports.iter().filter(|r| r.outcome == "matched").count() >= 3);
    assert_eq!(m.dropped_inputs().speed, 20);
}

#[test]
fn odd_speed_does_not_postpone_silence() {
    for speed in [1, 3900] {
        let mut m = Matcher::new(geometry(), Config::default()).unwrap();
        let p = Packet {
            slot: 0,
            speed_q6: 19200,
            samples: [Sample::default(); 4],
        };
        m.push(START, Input::Lds(p)).unwrap();
        m.push(
            START + MS,
            Input::Lds(Packet {
                slot: 1,
                speed_q6: speed,
                ..p
            }),
        )
        .unwrap();
        assert!(m.revolution <= m.nominal_revolution * 13 / 10);
        m.advance_to(START + 501 * MS);
        assert_eq!(m.estimate().state, State::NoLds, "speed {speed}");
        assert_eq!(m.dropped_inputs().speed, u64::from(speed == 1));
    }
}

#[test]
fn assembler_resumes_after_speed_changes_and_missing_slots() {
    let nominal = AP_HZ / 5;
    let slow = 2 * nominal;
    let p = |slot, tick, speed_q6| TimedPacket {
        tick,
        packet: Packet {
            slot,
            speed_q6,
            samples: [Sample::default(); 4],
        },
    };
    for (current, next) in [(nominal, slow), (slow, nominal)] {
        let mut a = Assembler::default();
        a.push(
            p(0, START, (AP_HZ * 3840 / current) as u16),
            current,
            current,
        );
        let gap = 20 * (current + next) / (2 * 90);
        a.push(p(20, START + gap, (AP_HZ * 3840 / next) as u16), next, next);
        assert_eq!(a.packets.last().unwrap().packet.slot, 20);
    }
}

#[test]
fn outlying_field_pose_is_a_zero_likelihood() {
    let mut field = Field::new();
    for xy in [-1e20, 1e20] {
        field.prepare(
            &Grid::default(),
            Pose {
                x: xy,
                y: xy,
                yaw: 0.0,
            },
            6.0,
        );
        let [x, y] = field.point(xy, xy);
        assert_eq!(field.sample(x, y), 0);
    }
}

#[test]
fn window_grows_with_progress_and_is_capped_and_reset() {
    let mut tracking = Tracking::new(State::Tracking);
    let distance = MotionExtent {
        driven: [0.25, 8.0_f64.to_radians()],
        unknown: [0.0; 2],
    };
    let base = tracking.window(distance, false);
    assert_eq!((base.xy, base.yaw, base.wide), (120, 16, false));
    tracking.failed = 1;
    let growing = tracking.window(distance, false);
    assert_eq!((growing.xy, growing.yaw, growing.wide), (200, 24, true));
    let huge = MotionExtent {
        driven: [40.0, 40.0],
        unknown: [4.0, 4.0],
    };
    for slip in [true, false] {
        let capped = tracking.window(huge, slip);
        assert_eq!((capped.xy, capped.yaw), (600, 80));
    }
    tracking.last_distance = huge;
    tracking.failed = 0;
    let reset = tracking.window(huge, false);
    assert_eq!((reset.xy, reset.yaw), (120, 16));
}

#[test]
fn bias_calibration_is_bounded_in_both_directions() {
    let g = geometry();
    for sign in [-1.0, 1.0] {
        let mut odom = Odometry::default();
        for n in 0..=20 {
            odom.push(
                n * STEP,
                Motion {
                    gyro_z: sign * 0.09,
                    ..stopped(n * STEP)
                },
                g,
            );
        }
        odom.confirm_stationary(5 * STEP, 20 * STEP);
        assert_eq!(odom.latest().unwrap().2, sign * 0.035);
    }
}

#[test]
fn no_lds_discards_partial_turn_and_resumes_on_clean_scan() {
    let g = geometry();
    let (end, mut events) = packet_events(
        &Floor::hall(),
        g,
        &[300; 11],
        |_| reference_pose(),
        |turn, p| match turn {
            3 => p.slot < 32,
            4..=6 => false,
            7 => p.slot >= 20,
            _ => true,
        },
    );
    add_motion(&mut events, end, stopped);
    let silent = run(
        g,
        Config::default(),
        &events[..events.partition_point(|e| e.0 <= 1350 * MS)],
        37,
    );
    assert_eq!(silent.estimate().state, State::NoLds);
    assert_eq!(silent.grid().revision, 1);
    let resumed = run(g, Config::default(), &events, 37);
    assert_eq!(resumed.estimate().state, State::Tracking);
    assert_eq!(resumed.grid().revision, silent.grid().revision);
    let reports: Vec<_> = resumed.reports.iter().collect();
    assert_eq!(reports.len(), 6);
    assert!(reports[3..]
        .iter()
        .all(|r| r.outcome == "matched" && r.slots == 90));
}

#[test]
fn recording_starting_mid_turn_seeds_only_from_the_next_turn() {
    let g = geometry();
    let (end, mut events) = packet_events(
        &Floor::hall(),
        g,
        &[300; 4],
        |_| reference_pose(),
        |turn, p| turn != 0 || p.slot >= 15,
    );
    add_motion(&mut events, end, stopped);
    let m = run(g, Config::default(), &events, 37);
    assert_eq!(m.reports.len(), 3);
    assert_eq!(m.reports[0].slots, 90);
    assert_eq!(m.reports[0].outcome, "predicted");
    assert!(m.reports[0].reference >= START + 2 * AP_HZ / 5);
    assert_eq!(m.estimate().state, State::Tracking);
}

#[test]
fn gap_over_one_and_a_half_revolutions_drops_partial_scan_before_silence() {
    let mut a = Assembler::default();
    let period = AP_HZ / 5;
    let packet = |slot, tick| TimedPacket {
        tick,
        packet: Packet {
            slot,
            speed_q6: 19200,
            samples: [Sample::default(); 4],
        },
    };
    for slot in 0..70 {
        a.push(
            packet(slot, START + u64::from(slot) * period / 90),
            period,
            period,
        );
    }
    let resume = START + 69 * period / 90 + period * 3 / 2 + 1;
    assert!(!a.push(packet(89, resume), period, period));
    assert!(a.pending.is_empty());
    assert!(a.packets.is_empty());
    for slot in 0..90 {
        a.push(
            packet(slot, resume + (1 + u64::from(slot)) * period / 90),
            period,
            period,
        );
    }
    assert_eq!(a.pending.len(), 1);
    assert_eq!(a.pending[0].len(), 90);
}

#[test]
fn field_recenters_without_a_grid_revision_and_scores_new_walls() {
    let mut grid = Grid::default();
    let origin = [12.025, 0.025];
    let hit = [12.525, 0.025];
    grid.insert(
        Pose::default(),
        &[Ray {
            bin: 0,
            delivery_tick: 0,
            local_hit: hit,
            origin,
            hit,
        }],
    );
    let revision = grid.view().revision;
    let mut field = Field::new();
    field.prepare(&grid, Pose::default(), 6.0);
    let [x, y] = field.point(hit[0], hit[1]);
    assert_eq!(field.sample(x, y), 0);
    field.prepare(
        &grid,
        Pose {
            x: 12.0,
            ..Pose::default()
        },
        6.0,
    );
    let [x, y] = field.point(hit[0], hit[1]);
    assert_eq!(field.sample(x, y), 255);
    assert_eq!(grid.view().revision, revision);
}

#[test]
fn boundary_hit_is_recorded_only_on_the_inside() {
    let edge = SIZE as f64 * CELL / 2.0;
    let make = |hit| Ray {
        bin: 0,
        delivery_tick: 0,
        local_hit: hit,
        hit,
        origin: [edge - 0.3, 0.025],
    };
    let mut grid = Grid::default();
    for _ in 0..2 {
        grid.insert(Pose::default(), &[make([edge + 0.01, 0.025])]);
    }
    let last = (SIZE / 2) * SIZE + SIZE - 1;
    assert_eq!(grid.view().classes[last], 255);
    assert_eq!(grid.view().boundary_hits, 2);
    for _ in 0..2 {
        grid.insert(Pose::default(), &[make([edge - 0.025, 0.025])]);
    }
    assert_eq!(grid.view().classes[last], 1);
    assert_eq!(grid.view().boundary_hits, 2);
}

#[test]
fn edge_winner_is_rejected_even_with_wall_support() {
    let g = geometry();
    let (end, mut events) = packet_events(
        &Floor::hall(),
        g,
        &[300; 3],
        |_| reference_pose(),
        |_, _| true,
    );
    add_motion(&mut events, end, stopped);
    let mut m = run(g, Config::default(), &events, 37);
    let turn = m.next_turn().unwrap();
    let predicted = Pose {
        x: 0.20,
        ..Pose::default()
    };
    let t = &mut m.tracking;
    t.field.prepare(&t.grid, predicted, 6.2);
    let result = search::find(
        &t.field,
        predicted,
        &turn.rays,
        Window {
            xy: 120,
            yaw: 16,
            wide: false,
        },
        false,
    );
    assert_eq!(result.reason, "search_edge", "{:?}", result.quality);
    assert!(result.quality.edge && result.quality.support > 0.55);
    assert!(result.delta.is_none());
}

#[test]
fn projected_pose_without_wall_support_is_rejected() {
    let mut grid = Grid::default();
    let mut scan = Vec::new();
    let mut map_rays = Vec::new();
    // Observe the ends of the walls, where a yaw error has a large
    // normal component even if the body centre is accurately predicted.
    for i in -99_i32..=99 {
        let v = f64::from(i) * CELL + 0.025;
        for hit in [[v, 5.025], [-5.025, v], [v, -5.025], [5.025, v]] {
            let ray = Ray {
                bin: 0,
                delivery_tick: 0,
                local_hit: hit,
                hit,
                origin: [0.0; 2],
            };
            map_rays.push(ray);
            if i.abs() >= 65 {
                scan.push(ray);
            }
        }
    }
    scan.sort_by(|a, b| {
        a.hit[1]
            .atan2(a.hit[0])
            .total_cmp(&b.hit[1].atan2(b.hit[0]))
    });
    grid.insert(Pose::default(), &map_rays);
    let mut field = Field::new();
    let prediction = Pose {
        yaw: 3.5_f64.to_radians(),
        ..Pose::default()
    };
    field.prepare(&grid, prediction, 7.5);
    let result = search::find(
        &field,
        prediction,
        &scan,
        Window {
            xy: 120,
            yaw: 16,
            wide: false,
        },
        false,
    );
    assert_eq!(result.reason, "projected_support", "{:?}", result.quality);
    assert!(result.quality.support > 0.55);
    assert!(!result.quality.yaw_observable);
    assert!(result.delta.is_none());
}

#[test]
fn rejected_lds_fields_still_obey_the_open_tick_contract() {
    let mut m = Matcher::new(geometry(), Config::default()).unwrap();
    let invalid = Input::Lds(Packet {
        slot: 255,
        speed_q6: 19200,
        samples: [Sample::default(); 4],
    });
    m.push(START, invalid).unwrap();
    assert!(m.push(START - 1, invalid).is_err());
    m.advance_to(START);
    assert!(m.push(START, invalid).is_err());
    assert_eq!(m.dropped_inputs().fields, 1);
}
