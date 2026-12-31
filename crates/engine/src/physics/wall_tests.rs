// SPDX-License-Identifier: Apache-2.0
use super::*;

const DEG: f64 = std::f64::consts::PI / 180.0;
const TABLE: [f64; 12] = [
    4096.0, 3415.0, 2886.0, 2520.0, 2214.0, 1978.0, 1773.0, 1623.0, 1477.0, 1368.0, 1275.0, 1188.0,
];

fn response() -> description::WallResponse {
    description::s50()
        .model
        .sensors
        .iter()
        .find_map(|s| s.wall.clone())
        .expect("the S50 model has a wall response")
}

/// The firmware's own conversion of a 20 ms mean, established by
/// interoperability analysis:
/// zero above the first knot, 55 below the last, else interpolation
/// rounded to the nearest millimetre.
fn firmware_mm(mean: f64) -> u32 {
    if mean > TABLE[0] {
        return 0;
    }
    if mean < TABLE[11] {
        return 55;
    }
    let i = (0..11).find(|&i| mean >= TABLE[i + 1]).unwrap();
    (5.0 * i as f64 + 5.0 * (TABLE[i] - mean) / (TABLE[i] - TABLE[i + 1]) + 0.5).floor() as u32
}

/// A walled 4 m room of 5 cm cells, the robot facing +X at `at`.
fn in_room(at: [f64; 3]) -> Worker {
    let room: String = (0..80)
        .flat_map(|j| (0..80).map(move |i| (i, j)))
        .map(|(i, j)| {
            if i == 0 || j == 0 || i == 79 || j == 79 {
                '#'
            } else {
                '.'
            }
        })
        .collect();
    let mut w = Worker::new();
    let scan = lidar::Lidar::new(80, 80, 0.05, &room, at, 0, [0.0; 3])
        .unwrap()
        .with_sensor(description::s50().scanner());
    w.handle(Request::LoadLidar(Box::new(scan)));
    // What the bench's ContactUpdate does after a scene is attached.
    w.reading = w.read();
    w
}

/// The robot beside the south wall (its face at y = 0.05), which is on
/// its right, with `gap` m between the widest part of its shell and the
/// wall.
fn beside_wall(gap: f64) -> Worker {
    in_room([2.0, 0.05 + 0.1765 + gap, 0.0])
}

fn walls(events: &[Event]) -> Vec<(u64, u16)> {
    events
        .iter()
        .filter_map(|e| match e.signal {
            Signal::Wall { level } => Some((e.tick, (level * 4096.) as u16)),
            _ => None,
        })
        .collect()
}

#[test]
fn the_model_gives_the_firmware_table() {
    let r = response();
    assert_eq!(r.counts, TABLE);
    assert_eq!((r.spacing, r.miss, r.near), (5.0, 1023, 3415));
}

#[test]
fn the_curve_inverts_the_table_and_clamps_at_both_ends() {
    let r = response();
    let mm = |d: f64| wall_code(&r, Some(d / 1000.0));
    for (i, counts) in TABLE.iter().enumerate().skip(1) {
        assert_eq!(f64::from(mm(5.0 * i as f64)), *counts, "knot {i}");
    }
    // Halfway between knots: the mean of their counts, rounded up.
    assert_eq!(mm(7.5), 3151);
    assert_eq!(mm(52.5), 1232);
    assert_eq!(mm(29.48), 1794);
    // Nearer than the first knot, down to touching or inside the wall.
    assert_eq!([mm(4.999), mm(2.0), mm(0.0)], [3415; 3]);
    // No return, or one beyond the last knot.
    assert_eq!(wall_code(&r, None), 1023);
    assert_eq!([mm(55.001), mm(100.0), mm(150.0)], [1023; 3]);
    // The firmware turns every code back into the distance the ray had,
    // within the rounding of its table and of the millimetre.
    let mut d = 5.0;
    while d <= 55.0 {
        let (code, got) = (mm(d), f64::from(firmware_mm(f64::from(mm(d)))));
        assert!((got - d).abs() <= 0.6, "{d} mm: code {code} reads {got} mm");
        d += 0.01;
    }
    assert_eq!(
        [
            firmware_mm(1023.0),
            firmware_mm(f64::from(wall_code(&r, None)))
        ],
        [55, 55]
    );
}

#[test]
fn a_ray_sees_a_box_wall_at_the_distance_its_geometry_gives() {
    let hit = |origin: [f64; 3], direction: [f64; 3]| {
        let wall = dynamics::Block {
            center: [0.0, 1.0, 0.5],
            half: [2.0, 0.1, 0.5],
            yaw: 0.0,
            friction: 0.5,
        };
        wall_ray(&[wall], origin, direction, 2.0)
    };
    // Wall face at y = 0.9.
    assert!((hit([0.0, 0.0, 0.2], [0.0, 3.0, 0.0]).unwrap() - 0.9).abs() < 1e-12);
    assert!((hit([0.0, 0.0, 0.2], [1.0, 1.0, 0.0]).unwrap() - 0.9 * 2f64.sqrt()).abs() < 1e-12);
    // Away from it, parallel to it, past its end, over it, too short.
    assert_eq!(hit([0.0, 0.0, 0.2], [0.0, -1.0, 0.0]), None);
    assert_eq!(hit([0.0, 0.0, 0.2], [1.0, 0.0, 0.0]), None);
    assert_eq!(hit([5.0, 0.0, 0.2], [0.0, 1.0, 0.0]), None);
    assert_eq!(hit([0.0, 0.0, 1.2], [0.0, 1.0, 0.0]), None);
    assert_eq!(wall_ray(&[], [0.0; 3], [1.0, 0.0, 0.0], 2.0), None);
    assert_eq!(hit([0.0, 0.0, 0.2], [0.0; 3]), None);
    // Inside the box: zero.
    assert_eq!(hit([0.0, 1.0, 0.2], [0.0, 1.0, 0.0]), Some(0.0));
    // A turned box: a 45 degree wall through (1, 0), face nearest the origin.
    let turned = dynamics::Block {
        center: [1.0, 0.0, 0.5],
        half: [2.0, 0.1, 0.5],
        yaw: std::f64::consts::FRAC_PI_4,
        friction: 0.5,
    };
    let d = wall_ray(&[turned], [0.0, 0.0, 0.2], [1.0, 0.0, 0.0], 3.0).unwrap();
    // The face lies 0.1 m from the line through (1, 0) at 45 degrees:
    // x - 0.1 sqrt(2) along the x axis.
    assert!((d - (1.0 - 0.1 * 2f64.sqrt())).abs() < 1e-12, "{d}");
}

#[test]
fn the_edge_offset_is_the_beams_path_inside_the_navigation_circle() {
    let fit = Worker::new().fit;
    let w = fit.wall.as_ref().unwrap();
    // From (39.18, -160.21) mm along -64 degrees the beam leaves the
    // 175 mm circle after 10.29 mm.
    assert!((w.edge * 1000.0 - 10.29).abs() < 0.01, "{}", w.edge);
    assert!((w.range - (0.055 + w.edge)).abs() < 1e-12);
    // Its bearing there is -75.54 degrees, near the navigation's -75.7.
    let end = [
        w.position[0] + w.edge * w.look[0],
        w.position[1] + w.edge * w.look[1],
    ];
    assert!((end[0].hypot(end[1]) - 0.175).abs() < 1e-9);
    assert!(
        (end[1].atan2(end[0]) / DEG + 75.54).abs() < 0.01,
        "{}",
        end[1].atan2(end[0]) / DEG
    );
    // The navigation's own origin, 43.22 mm and -169.58 mm, is 10.19 mm
    // out on the beam and 0.47 mm off it.
    let (dx, dy) = (0.04322 - w.position[0], -0.16958 - w.position[1]);
    let (out, off) = (
        dx * w.look[0] + dy * w.look[1],
        dx * w.look[1] - dy * w.look[0],
    );
    assert!(
        (out * 1000.0 - 10.19).abs() < 0.01 && (off * 1000.0).abs() < 0.5,
        "{out} {off}"
    );
    // An origin outside the circle, or a beam that points away, has none.
    assert_eq!(edge_offset([0.3, 0.0, 0.0], [1.0, 0.0, 0.0], 0.175), 0.0);
    assert!((edge_offset([0.0; 3], [0.0, -1.0, 0.0], 0.175) - 0.175).abs() < 1e-12);
}

#[test]
fn beside_a_wall_the_distance_is_the_ray_minus_the_edge_offset() {
    // The ray keeps the chassis configuration's pose: origin (39.18,
    // -160.21) mm, yaw -64 degrees about +Z. The wall is parallel to the
    // heading, so the ray is the lateral distance over sin 64.
    let w = beside_wall(0.010);
    let fit = w.fit.wall.as_ref().unwrap();
    let (look, at, edge) = (fit.look, fit.position, fit.edge);
    assert!(
        (look[0] - (-64.0 * DEG).cos()).abs() < 1e-5
            && (look[1] - (-64.0 * DEG).sin()).abs() < 1e-5,
        "{look:?}"
    );
    assert!(
        (at[0] - 0.03918).abs() < 1e-9
            && (at[1] + 0.16021).abs() < 1e-9
            && (at[2] - 0.042).abs() < 1e-9,
        "{at:?}"
    );
    let r = response();
    // The shell is a cylinder of 176.5 mm: the ray is (16.29 + g) / sin
    // 64 and the reported distance that minus 10.29 mm.
    let ray = |gap: f64| (0.1765 + gap - 0.16021) / (64.0 * DEG).sin() * 1000.0;
    let edge_mm = edge * 1000.0;
    for (gap, ray_want, d_want) in [
        (0.0, 18.12, 7.83),
        (0.0037, 22.24, 11.95),
        (0.005, 23.69, 13.40),
        (0.010, 29.25, 18.96),
        (0.020, 40.38, 30.09),
        (0.040, 62.63, 52.34),
        (0.050, 73.75, 63.46),
    ] {
        let w = beside_wall(gap);
        let seen = w.read().wall.map(|d| d * 1000.0);
        let code = wall_code(&r, w.read().wall);
        println!(
            "gap {:5.1} mm: d {seen:?} mm, code {code}, firmware {} mm (ray {:.2})",
            gap * 1000.0,
            firmware_mm(f64::from(code)),
            ray(gap)
        );
        assert!(
            (ray(gap) - ray_want).abs() < 0.01 && (ray(gap) - edge_mm - d_want).abs() < 0.02,
            "gap {gap}"
        );
        if d_want <= 55.0 {
            let seen = seen.expect("a wall in range");
            assert!(
                (seen - d_want).abs() < 0.02,
                "gap {gap}: {seen} vs {d_want}"
            );
        } else {
            // Beyond the last knot after the subtraction: no hit.
            assert_eq!(seen, None, "gap {gap}");
            assert_eq!(code, 1023);
        }
    }
    // The navigation software regulates the reading to 12 mm
    // (interoperability analysis): g = 3.7 mm.
    let w = beside_wall(0.0037);
    let reported = f64::from(firmware_mm(f64::from(wall_code(&r, w.read().wall))));
    assert!((reported - 12.0).abs() <= 0.5, "{reported}");
    // At contact the reading is 7.8 mm, so 12 mm needs no pushing in.
    let w = beside_wall(0.0);
    let reported = f64::from(firmware_mm(f64::from(wall_code(&r, w.read().wall))));
    assert!((reported - 7.83).abs() <= 0.5, "{reported}");
    // Open floor with no wall in sight: the miss code.
    let free = Worker::new();
    assert_eq!(free.read().wall, None);
    assert_eq!(wall_code(&r, free.read().wall), 1023);
}

#[test]
fn the_shell_is_the_outer_surface_the_gap_is_measured_from() {
    for (gap, touching) in [(0.003, false), (-0.003, true)] {
        let mut w = beside_wall(gap);
        let mut now = 0;
        let mut touched = false;
        for _ in 0..8 {
            w.step(now, [0.0; 2]);
            now += SPAN;
            touched |= w.dynamics.state().touching;
        }
        assert_eq!(touched, touching, "gap {gap}");
    }
}

/// Steps of a drive beside the wall, from the worker's events.
fn drive(duty: [f64; 2], spans: u64) -> (Vec<Event>, Worker) {
    let mut w = beside_wall(0.010);
    let mut events = Vec::new();
    for k in 0..spans {
        let now = k * SPAN;
        let span = w.step(now, duty);
        assert!(
            span.iter().all(|e| e.tick >= now && e.tick < now + SPAN),
            "{span:?} outside the span at {now}"
        );
        assert!(span.windows(2).all(|p| p[0].tick <= p[1].tick));
        events.extend(span);
    }
    (events, w)
}

#[test]
fn wall_events_are_reported_at_the_span_start_only_when_the_code_changes() {
    let (events, w) = drive([0.4, 0.35], 300);
    let codes = walls(&events);
    let distinct: std::collections::BTreeSet<_> = codes.iter().map(|c| c.1).collect();
    println!(
        "{} wall events, {} distinct codes, first {:?}, last {:?}",
        codes.len(),
        distinct.len(),
        codes[0],
        codes.last().unwrap()
    );
    // The first step reports the level the MCU does not have yet, at
    // its start; every event sits on a span boundary, and no event
    // repeats the code before it.
    assert_eq!(codes[0].0, 0);
    assert!(codes.iter().all(|(t, _)| t % SPAN == 0));
    assert!(codes
        .windows(2)
        .all(|p| p[0].1 != p[1].1 && p[0].0 < p[1].0));
    assert!(
        distinct.len() > 5,
        "the robot moves along the wall: {distinct:?}"
    );
    assert_eq!(w.wall, Some(f64::from(codes.last().unwrap().1) / 4096.));
    // The same inputs give the same events, bit for bit.
    let (again, _) = drive([0.4, 0.35], 300);
    assert_eq!(events, again);
}

#[test]
fn a_robot_at_rest_reports_its_code_once_and_the_queue_is_state() {
    let mut w = beside_wall(0.010);
    let code = wall_code(&response(), w.read().wall);
    let first = w.step(0, [0.0; 2]);
    assert_eq!(walls(&first), [(0, code)]);
    let again = w.step(SPAN, [0.0; 2]);
    assert!(walls(&again).is_empty(), "{again:?}");
    // The snapshot carries the events still to be applied.
    let Reply::Snapshot(snap) = w.handle(Request::LidarFlushSnapshot(SPAN)) else {
        panic!()
    };
    assert!(walls(&snap.pending).is_empty());
    let mut w = beside_wall(0.010);
    w.step(0, [0.0; 2]);
    let Reply::Snapshot(snap) = w.handle(Request::LidarFlushSnapshot(0)) else {
        panic!()
    };
    assert_eq!(walls(&snap.pending).len(), 1);
    // A board that restarted holds no code: it is reported again, and a
    // robot with the code already applied reports nothing.
    w.handle(Request::BoardRestarted { edge: None });
    assert_eq!(w.wall, None);
    let Reply::ContactUpdate(events) = w.handle(Request::ContactUpdate(5 * SPAN)) else {
        panic!()
    };
    let [(tick, code)] = walls(&events)[..] else {
        panic!("{events:?}")
    };
    assert_eq!((tick, Some(f64::from(code) / 4096.)), (5 * SPAN, w.wall));
    let Reply::ContactUpdate(events) = w.handle(Request::ContactUpdate(6 * SPAN)) else {
        panic!()
    };
    assert!(walls(&events).is_empty());
    // A wall that appears after the robot stood still is reported.
    w.handle(Request::LoadLidar(Box::new(
        lidar::Lidar::new(1, 1, 1.0, ".", [0.5, 0.5, 0.0], 0, [0.0; 3])
            .unwrap()
            .with_sensor(description::s50().scanner()),
    )));
    let Reply::ContactUpdate(events) = w.handle(Request::ContactUpdate(7 * SPAN)) else {
        panic!()
    };
    assert_eq!(walls(&events), [(7 * SPAN, 1023)]);
}

#[test]
fn a_model_without_the_response_produces_no_wall_events() {
    let s6 =
        description::Robot::parse(include_str!("../../../../robots/s6-pure/robot.sdf")).unwrap();
    assert!(s6.model.sensors.iter().all(|s| s.wall.is_none()));
    let mut w = Worker::with_model(&s6.model);
    assert!(w.fit.wall.is_none());
    let mut events = Vec::new();
    for k in 0..60 {
        events.extend(w.step(k * SPAN, [0.3, 0.2]));
    }
    events.extend(w.contact_update(60 * SPAN));
    assert!(walls(&events).is_empty() && w.wall.is_none(), "{events:?}");
}
