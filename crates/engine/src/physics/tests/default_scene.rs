// SPDX-License-Identifier: Apache-2.0
// The public default scene (`scenes/default`), a child module of `physics::tests`.
// It needs no private material: these tests keep the map's station, soft
// furniture, floor surfaces, rooms and start poses in place.
use super::*;

fn folder() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/default")
}

fn spec() -> crate::library_runner::engine::SceneSpec {
    let command = crate::scene::json::scene_file(&folder().join("house.json")).unwrap();
    crate::library_runner::engine::SceneSpec::parse(&command).unwrap()
}

/// The scene as a run loads it, the robot at `at` in map metres. Loading
/// refuses a soft body that overlaps the mesh, so a rigid copy of the sofa
/// or of the beanbag left behind fails here.
fn scan(spec: &crate::library_runner::engine::SceneSpec, at: [f64; 3]) -> lidar::Lidar {
    lidar::Lidar::new(spec.width, spec.height, spec.cell, &spec.grid, at, 0, [0.; 3])
        .unwrap()
        .with_sensor(description::s50().scanner())
        .with_ground(&spec.ground)
        .unwrap()
}

/// A robot in the scene, driven at commanded wheel speeds.
struct Drive {
    rig: Rig,
    seated: bool,
    pressed: bool,
    bumps: usize,
}

impl Drive {
    fn new(at: [f64; 3]) -> Self {
        let spec = spec();
        let mut rig = Rig::new();
        rig.w.handle(Request::LoadLidar(Box::new(scan(&spec, at))));
        Self { rig, seated: false, pressed: false, bumps: 0 }
    }

    fn run(&mut self, seconds: f64, speed: f64) {
        for _ in 0..(seconds * 400.0) as u64 {
            let rim = self.rig.rim();
            let mut duty = [0.0; 2];
            if speed != 0.0 {
                for i in 0..2 {
                    let error = speed - rim[i];
                    self.rig.integ[i] = (self.rig.integ[i] + 0.03 * error).clamp(-1.0, 1.0);
                    duty[i] = (self.rig.integ[i] + 0.8 * error).clamp(-1.0, 1.0);
                }
            } else {
                self.rig.integ = [0.0; 2];
            }
            for event in self.rig.w.step(self.rig.k * SPAN, duty) {
                match event.signal {
                    Signal::Dock { seated, .. } => self.seated = seated,
                    Signal::Bumper { closed, .. } => {
                        self.pressed = closed;
                        self.bumps += usize::from(closed);
                    }
                    _ => {}
                }
            }
            self.rig.k += 1;
            let state = self.rig.w.dynamics.state();
            assert!(state.axle.iter().chain(&state.attitude).all(|v| v.is_finite()));
        }
    }

    /// Advance of the axle along the starting heading, m.
    fn advance(&self) -> f64 {
        self.rig.w.dynamics.state().axle[0]
    }
}

#[test]
fn default_scene_keeps_its_station_soft_furniture_surfaces_and_rooms() {
    let folder = folder();
    let scene = std::fs::read_to_string(folder.join("house.json")).unwrap();
    // Relative, so the same file works in the tree and in every package,
    // where robots/ lies beside scenes/.
    assert!(scene.contains(r#""dockFile": "../../robots/s50/dock.sdf""#));
    for (id, room) in (16..).zip(["Bedroom", "Office", "Entrance", "Living Room", "Kitchen", "Bathroom"]) {
        let entry = format!("\"id\": {id},\n      \"name\": \"{room}\"");
        assert!(scene.contains(&entry), "room {id} {room}");
    }
    assert_eq!(scene.matches("\"id\":").count(), 6);

    let surfaces = std::fs::read_to_string(folder.join("surfaces.xml")).unwrap();
    for (surface, count) in [("laminate_wood", 5), ("dry_tile", 8), ("low_pile_carpet", 2), ("metal", 4)] {
        assert_eq!(surfaces.matches(&format!("surface=\"{surface}\"")).count(), count, "{surface}");
    }

    let soft = crate::physics::soft::load(&folder.join("furniture.xml")).unwrap();
    assert_eq!(soft.iter().map(|s| s.element()).collect::<Vec<_>>(), ["sack", "upholstery"]);

    let spec = spec();
    let robot = description::s50();
    // The bench's `start`, then the start of a run, on the station.
    for at in [[6.775, 4.775, 0.0], spec.start] {
        let scan = scan(&spec, at);
        assert!(scan.can_place(robot.shell([0.0; 3]), robot.radius), "{at:?} is not clear");
        assert!(scan.dock.is_some());
        assert_eq!(scan.furnishings.len(), 2);
    }
    // Under the television table, back to the living room wall.
    let under_tv = crate::dock::Placement {
        at: [6.94, 3.101, std::f64::consts::FRAC_PI_2],
        file: spec.ground.dock.as_ref().unwrap().file.clone(),
    };
    let placed = spec.ground.dock.as_ref().unwrap();
    assert!(placed.at.iter().zip(under_tv.at).all(|(a, b)| (a - b).abs() < 1e-8));
}

#[test]
fn default_scene_loads_for_every_public_robot() {
    let spec = spec();
    // The default robot has the tests around this one.
    for entry in &sweepersim_robot_catalog::ROBOTS[1..] {
        let robot = description::resolve_value(entry.name).unwrap().robot;
        // As a session starts it: a robot with a station of its own seats on
        // that one.
        let mut own = self::spec();
        crate::host::seat(&mut own, &robot, &crate::session::StartPose::Dock).unwrap();
        for at in [[6.775, 4.775, 0.0], own.start] {
            let scan = lidar::Lidar::new(spec.width, spec.height, spec.cell, &spec.grid, at, 0, [0.; 3])
                .unwrap()
                .with_sensor(robot.scanner())
                .with_ground_for(&spec.ground, &robot)
                .unwrap();
            assert!(scan.can_place_for(robot.shell([0.0; 3]), robot.radius, &robot.model), "{} {at:?}", robot.name);
        }
    }
}

#[test]
fn default_scene_dock_seats_releases_and_takes_the_robot_back() {
    let mut robot = Drive::new(spec().start);
    robot.run(1.0, 0.0);
    assert!(robot.seated, "a run starts on the station");
    robot.run(3.0, -0.1);
    assert!(!robot.seated && robot.advance() < -0.2, "backed {} m", robot.advance());
    for _ in 0..80 {
        if robot.seated {
            break;
        }
        robot.run(0.1, 0.1);
    }
    robot.run(1.0, 0.0);
    assert!(robot.seated, "did not seat again at {} m", robot.advance());
}

#[test]
fn default_scene_sofa_and_beanbag_give_way_trip_the_bumper_and_recover() {
    use std::f64::consts::FRAC_PI_2;
    // Body order of furniture.xml: the beanbag, then the sofa.
    for (name, at, index, least_dent, left_over) in [
        ("sofa", [7.6, 5.3, FRAC_PI_2], 1, 0.005, 0.001),
        // The beanbag's filling keeps part of the dent (`retained`).
        ("beanbag", [9.3, 5.25, FRAC_PI_2], 0, 0.040, 0.045),
    ] {
        let mut robot = Drive::new(at);
        robot.run(0.3, 0.0);
        for _ in 0..80 {
            if robot.bumps > 0 {
                break;
            }
            robot.run(0.1, 0.2);
        }
        assert!(robot.bumps > 0, "{name}: no bumper");
        robot.run(0.5, 0.2);
        let dent = robot.rig.w.dynamics.soft_stats(index).dent;
        assert!(dent > least_dent, "{name}: dent {dent}");
        robot.run(2.0, -0.12);
        assert!(!robot.pressed, "{name}: bumper stays closed");
        robot.run(5.0, 0.0);
        let after = robot.rig.w.dynamics.soft_stats(index).dent;
        assert!(after < left_over && after < 0.5 * dent, "{name}: {after} of {dent} m remains");
    }
}

/// The aluminium profiles under the doors: room, clear opening x0..x1, door
/// line y and the x on which a robot clears the open leaf, map metres. Their
/// sizes are estimates (surfaces.xml).
const PROFILES: [(&str, [f64; 2], f64, f64); 3] = [
    ("Bathroom", [1.60, 2.40], 8.65, 2.05),
    ("Bedroom", [2.30, 3.05], 6.75, 2.65),
    ("Kitchen", [5.45, 6.20], 8.65, 5.78),
];
const PROFILE_WIDTH: f64 = 0.035;

#[test]
fn default_scene_keeps_its_door_profiles() {
    let spec = spec();
    let mesh = MeshScene::load(&folder().join("house.mesh"), spec.width, spec.height, spec.cell, &spec.grid).unwrap();
    let height = |x: f64, y: f64| mesh.floor_height(x, y).unwrap();
    for (room, [x0, x1], line, _) in PROFILES {
        for i in 0..=20 {
            let x = x0 + 0.001 + (x1 - x0 - 0.002) * f64::from(i) / 20.0;
            let side = PROFILE_WIDTH / 2.0 + 0.001;
            let rise = height(x, line) - height(x, line - side).max(height(x, line + side));
            assert!((0.0029..0.0051).contains(&rise), "{room}: crown {rise} m above the floor at x {x}");
            // No step on either flank.
            let mut last = height(x, line - 0.025);
            for k in 1..=100 {
                let y = line - 0.025 + 0.0005 * f64::from(k);
                let z = height(x, y);
                assert!((z - last).abs() < 0.0004, "{room}: a step of {} m at {x} {y}", z - last);
                last = z;
            }
            // Far under the scanner (the rays pass the open leaf by).
            if x > x0 + 0.06 && x < x1 - 0.06 {
                assert!(mesh.ray([x, line - 0.05, 0.03], [0.0, 1.0, 0.0], 0.1).is_none(), "{room} at x {x}");
            }
        }
    }
    // The bathroom starts level with the hall's tile and falls to the drain.
    assert!((0.0005..0.0011).contains(&height(2.0, 8.668)), "{}", height(2.0, 8.668));
    let by_drain = -0.030 * (12.45 - 10.9) / 1.7;
    assert!((height(1.8, 10.9) - by_drain).abs() < 1e-5, "{}", height(1.8, 10.9));
    // No hall tile ends over the bathroom floor beside the door.
    let edge = height(1.45, 9.348) - height(1.45, 9.352);
    assert!(edge.abs() < 0.0003, "tile edge of {edge} m");
}

/// Drives from `start` until the axle has gone `distance` along `heading`,
/// forward or in reverse. Returns how far it got and whether the bumper
/// shell was pushed.
fn travel(run: &mut mats::Run, start: [f64; 3], heading: f64, speed: f64, distance: f64) -> (f64, bool) {
    let from = run.pose(start);
    let (mut gone, mut pressed) = (0.0, false);
    for _ in 0..((distance / speed.abs() + 1.5) * 10.0) as u32 {
        run.drive(0.1, speed, speed);
        pressed |= run.dynamics.state().bumper < -0.001;
        let at = run.pose(start);
        gone = (at[0] - from[0]) * heading.cos() + (at[1] - from[1]) * heading.sin();
        if gone >= distance {
            break;
        }
    }
    (gone, pressed)
}

fn ground(spec: &crate::library_runner::engine::SceneSpec) -> Arc<Ground> {
    Ground::load_for(&spec.ground, spec.width, spec.height, spec.cell, &spec.grid, spec.start, description::s50())
        .unwrap()
        .expect("a scene with ground")
}

#[test]
fn default_scene_door_profiles_are_crossed_both_ways() {
    use std::f64::consts::{FRAC_PI_2, PI};
    let spec = spec();
    let ground = ground(&spec);
    let check = |(room, _, line, x): (&str, [f64; 2], f64, f64)| {
        let mut failed = Vec::new();
        for normal in [FRAC_PI_2, -FRAC_PI_2] {
            for degrees in [0.0_f64, -45.0, -30.0, 30.0, 45.0] {
                let way = normal + degrees.to_radians();
                for speed in [0.2, -0.2] {
                    // From rest against the profile with the drive wheels
                    // or with the leading castor, and with a run up.
                    let castor = if speed > 0.0 { 0.16 } else { 0.03 };
                    for back in [0.03, castor, 0.2] {
                        let yaw = if speed > 0.0 { way } else { way + PI };
                        let start = [x - back * way.cos(), line - back * way.sin(), yaw];
                        let mut run = mats::Run::new(&spec, &ground, start);
                        // Past the profile with the whole robot's footprint.
                        let (gone, pressed) = travel(&mut run, start, way, speed, back + 0.16);
                        if gone < back + 0.16 || pressed {
                            failed.push(format!("{room} way {degrees} from {normal:.2}, speed {speed}, back {back}: {gone:.3} m, bumper {pressed}"));
                        }
                    }
                }
            }
        }
        // Stopped on it, lengthwise, square and askew: away both ways and
        // round.
        for yaw in [0.0, FRAC_PI_2, PI / 4.0] {
            let start = [x, line, yaw];
            for speed in [0.2, -0.2] {
                let mut run = mats::Run::new(&spec, &ground, start);
                let way = if speed > 0.0 { yaw } else { yaw + PI };
                // Lengthwise the run is along the doorway, between its jambs.
                let distance = 0.1;
                let (gone, _) = travel(&mut run, start, way, speed, distance);
                if gone < distance {
                    failed.push(format!("{room} stopped at {yaw:.2}, speed {speed}: {gone:.3} m"));
                }
            }
            let mut run = mats::Run::new(&spec, &ground, start);
            run.drive(1.0, -0.15, 0.15);
            let turned = (run.pose(start)[2] - yaw).abs();
            if turned < 0.5 {
                failed.push(format!("{room} stopped at {yaw:.2}: turned {turned:.2} rad"));
            }
        }
        failed
    };
    // One thread per door: each run builds the whole house.
    let failed: Vec<String> = std::thread::scope(|scope| {
        let check = &check;
        let doors = PROFILES.map(|door| scope.spawn(move || check(door)));
        doors.into_iter().flat_map(|d| d.join().unwrap()).collect()
    });
    assert!(failed.is_empty(), "{}", failed.join("\n"));
}

/// Beside the bathroom door the robot goes north off the hall tile's old
/// edge and comes back.
#[test]
fn default_scene_bathroom_floor_beside_the_door_is_left_in_reverse() {
    let spec = spec();
    let north = std::f64::consts::FRAC_PI_2;
    let start = [1.45, 9.20, north];
    let mut run = mats::Run::new(&spec, &ground(&spec), start);
    run.drive(1.0, 0.2, 0.2);
    let (gone, _) = travel(&mut run, start, -north, -0.2, 0.12);
    assert!(gone >= 0.12, "{gone} m back");
}
