// SPDX-License-Identifier: Apache-2.0
//! The station: what stops the scanner and the bumper, its beacons and contacts.

use super::*;

#[test]
fn dock_front_stops_the_laser_and_bumper_in_grid_and_mesh_scenes() {
    for mesh in [false, true] {
        // The robot and dock point along opposite map Y directions.
        let mut scan = sack_room()
            .with_ground(&crate::dock::fixture([2., 1.45, -FRAC_PI_2]))
            .unwrap();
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
        let down = w
            .dynamics
            .floor_ray([0.354, 0., 0.05], [0., 0., -1.], 0.1)
            .unwrap();
        assert!((down - 0.049).abs() < 1e-8, "plate at {}", 0.05 - down);
        let events = steps(&mut w, &mut 0, 1200, [0.4; 2]);
        let samples: Vec<_> = events
            .iter()
            .filter_map(|e| match e.signal {
                Signal::Dock { seated, .. } => Some((e.tick, seated)),
                _ => None,
            })
            .collect();
        assert_eq!(samples.first(), Some(&(0, false)));
        assert_eq!(samples.len(), 1200);
        assert!(samples
            .iter()
            .enumerate()
            .all(|(i, s)| s.0 == SPAN * i as u64));
        assert!(
            samples.iter().any(|s| s.1),
            "failed to seat at {:?}",
            w.body()
        );
        assert!(events
            .iter()
            .any(|e| matches!(e.signal, Signal::Bumper { closed: true, .. })));
        assert!((0.21..0.24).contains(&w.body().pose[0]));
        w.handle(Request::LoadLidar(Box::new(sack_room())));
        assert!(w.lidar.as_ref().unwrap().ahead().end[1] > 3.9);
        assert!(w.dynamics.obstacle_distance([0.42, 0., 0.05]) > 0.5);
    }
}

/// The K10+'s bay is more than its `upright`: beside the middle it stops the
/// scanner, a placed body and the physics.
#[test]
fn every_wall_of_a_station_reaches_the_scanner_placement_and_physics() {
    let mut ground = crate::dock::fixture([2., 1.45, -FRAC_PI_2]);
    ground.dock.as_mut().unwrap().file =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots/k10-plus/dock.sdf");
    let scan = sack_room().with_ground(&ground).unwrap();
    // A point of the station's own frame, in the world.
    let upright = scan.dock.as_ref().unwrap().walls[0].pose;
    let at = |x: f64, y: f64, z: f64| {
        let p = upright.transform_point([x - 0.072, y, z - 0.0575].into());
        [p.x, p.y, p.z]
    };
    for y in [-0.1, 0.1] {
        let (from, to) = (at(1., y, 0.083), at(0., y, 0.083));
        let towards = std::array::from_fn(|i| to[i] - from[i]);
        let out = 1. - scan.dock_ray(from, towards, 2.).unwrap();
        assert!((out - 0.189).abs() < 0.002, "scanner at {y} m aside: {out}");
        let [x, side, _] = at(0.32, y, 0.);
        assert!(
            !scan.can_place([x, side, 0.], 0.12025),
            "placed into the bay's wall at {y} m aside"
        );
    }
    let [x, side, _] = at(0.2786, 0., 0.);
    assert!(scan.can_place([x, side, 0.], 0.12025), "the seated place");
    let mut w = Worker::new();
    w.handle(Request::LoadLidar(Box::new(scan)));
    for y in [-0.1, 0.1] {
        let gap = w.dynamics.obstacle_distance(at(0.21, y, 0.05));
        assert!(gap < 0.03, "no wall in the physics at {y} m aside: {gap}");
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
    let edge = 4 * crate::tick::PER_MS;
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
    assert_eq!(
        inside,
        [4, 8, 12, 16, 24, 28].map(|ms| ms * crate::tick::PER_MS)
    );
}

#[test]
fn dock_contact_is_present_before_the_first_span_and_on_restart() {
    let scan = sack_room()
        .with_ground(&crate::dock::fixture([2., 1.232, -FRAC_PI_2]))
        .unwrap();
    let mut w = Worker::new();
    w.handle(Request::LoadLidar(Box::new(scan)));
    for restarted in [false, true] {
        if restarted {
            w.handle(Request::BoardRestarted { edge: None });
        }
        let events = w.contact_update(0);
        assert!(events
            .iter()
            .any(|e| matches!(e.signal, Signal::Dock { seated: true, .. })));
    }
    let events = steps(&mut w, &mut 0, 400, [0.; 2]);
    assert_eq!(
        events
            .iter()
            .filter(|e| matches!(e.signal, Signal::Dock { seated: true, .. }))
            .count(),
        400
    );
}
