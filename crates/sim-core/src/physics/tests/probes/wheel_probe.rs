// Wheel probe, a child module of `physics::tests`: where does a powered wheel
// stall, slip or hang? Ignored: it reads a local scene and writes text.
//
// `SWEEPERSIM_WHEEL_SCENE` names the scene JSON. Either `SWEEPERSIM_WHEEL_ROUTES` names a
// file of lines `NAME X Y YAW [SECONDS LEFT RIGHT]...` (start axle pose in
// map metres and radians, then rim speeds in m/s), printed with a trace and
// the final contacts, or `SWEEPERSIM_WHEEL_SWEEP` is `X0 Y0 X1 Y1 STEP HEADINGS`:
// from every placeable grid pose drive 1 s forward, 1.5 s back, turn each
// way and report the segments in which the robot is held.
// `SWEEPERSIM_WHEEL_RELIEF`, if set, keeps only poses over an uneven floor.
// `SWEEPERSIM_WHEEL_THREADS` (default 3) sweeps that many cases at once.
// Some of the probes run on macOS only; their helpers are unused elsewhere.
#![cfg_attr(not(target_os = "macos"), allow(dead_code, unused_imports))]
use super::*;

/// The commanded drive of the sweep: seconds, left and right rim speed.
const SWEEP: [(f64, f64, f64); 4] = [(1.0, 0.2, 0.2), (1.0, -0.2, -0.2), (0.8, -0.15, 0.15), (0.8, 0.15, -0.15)];

/// The mechanical engine alone in a scene, without the sensors: the same
/// bodies and floor the worker builds, a fraction of its cost.
pub(super) struct Run {
    pub(super) dynamics: crate::physics::dynamics::Dynamics,
    fit: Fit,
    integ: [f64; 2],
    half_track: f64,
}

impl Run {
    pub(super) fn new(spec: &crate::sil::native::SceneSpec, ground: &Arc<Ground>, pose: [f64; 3]) -> Self {
        let scan = lidar::Lidar::new(spec.width, spec.height, spec.cell, &spec.grid, pose, 0, [0.0; 3])
            .unwrap()
            .attach_ground(Some(ground.clone()))
            .unwrap();
        let (mesh, map_to_world) = scan.mesh_frame().expect("a mesh scene");
        let mut run = Self::on(&mesh, map_to_world, scan.relief(), &scan.region_friction());
        run.settle();
        run
    }

    /// The robot with its axle on the world origin, heading along +X, on
    /// `mesh`.
    fn on(
        mesh: &MeshScene,
        map_to_world: rapier3d_f64::prelude::Pose,
        relief: Option<Arc<Surface>>,
        regions: &[(u32, f64)],
    ) -> Self {
        let model = &robot::active().model;
        let fit = Fit::new(model);
        let mut dynamics = crate::physics::dynamics::Dynamics::new(model, fit.floor_friction);
        for _ in 0..SETTLE {
            dynamics.step([0.0; 2]);
        }
        let (axle, origin) = (dynamics.state().axle, dynamics.state().origin);
        dynamics.place(origin[0] - axle[0], origin[1] - axle[1], 0.0);
        dynamics.set_surface(relief);
        dynamics.install_mesh(mesh, map_to_world, WALL_FRICTION);
        dynamics.set_floor_regions(regions);
        let y = |n: &str| model.joints.iter().find(|j| j.name == n).unwrap().origin[1];
        let half_track = (y("drive_left") - y("drive_right")).abs() / 2.0;
        Self { dynamics, fit, integ: [0.0; 2], half_track }
    }

    fn settle(&mut self) {
        for _ in 0..200 {
            self.dynamics.step([0.0; 2]);
        }
    }

    fn rim(&self) -> [f64; 2] {
        let s = self.dynamics.state();
        [0, 1].map(|i| s.wheels[i].speed * self.fit.wheel[i])
    }

    /// The axle's map pose.
    pub(super) fn pose(&self, start: [f64; 3]) -> [f64; 3] {
        let s = self.dynamics.state();
        let (sn, cs) = start[2].sin_cos();
        let [u, b, _] = s.axle;
        [start[0] + cs * u - sn * b, start[1] + sn * u + cs * b, start[2] + s.attitude[2]]
    }

    /// The PI drive of the test rig on both rim speeds.
    pub(super) fn drive(&mut self, seconds: f64, left: f64, right: f64) {
        let target = [left, right];
        for _ in 0..(seconds / crate::physics::dynamics::DT).round() as u64 {
            let rim = self.rim();
            let mut duty = [0.0; 2];
            for i in 0..2 {
                let err = target[i] - rim[i];
                self.integ[i] = (self.integ[i] + 0.03 * err).clamp(-1.0, 1.0);
                duty[i] = (self.integ[i] + 0.8 * err).clamp(-1.0, 1.0);
            }
            self.dynamics.step(duty);
        }
    }

    fn line(&self, start: [f64; 3]) -> String {
        let s = self.dynamics.state();
        let [x, y, yaw] = self.pose(start);
        let rim = self.rim();
        format!(
            "x {x:.4} y {y:.4} yaw {yaw:.3} z {:.4} rim {:.3} {:.3} load {:.2} {:.2} castor {:.2} susp {:.4} {:.4} roll {:.2} pitch {:.2} bumper {:.4}",
            s.axle[2],
            rim[0],
            rim[1],
            s.wheels[0].load,
            s.wheels[1].load,
            s.caster_load,
            s.suspension[0],
            s.suspension[1],
            s.attitude[0].to_degrees(),
            s.attitude[1].to_degrees(),
            s.bumper
        )
    }

    fn contacts(&self, start: [f64; 3]) -> String {
        let robot = robot::active();
        let (sn, cs) = start[2].sin_cos();
        let mut out = String::new();
        for c in self.dynamics.contact_points() {
            if c.force > 0.05 {
                out.push_str(&format!(
                    "    {:14} force {:6.2} N normal ({:+.2} {:+.2} {:+.2}) at ({:.4} {:.4} {:+.4})\n",
                    robot.model.links[c.link].name,
                    c.force,
                    cs * c.normal[0] - sn * c.normal[1],
                    sn * c.normal[0] + cs * c.normal[1],
                    c.normal[2],
                    start[0] + cs * c.at[0] - sn * c.at[1],
                    start[1] + sn * c.at[0] + cs * c.at[1],
                    c.at[2]
                ));
            }
        }
        out
    }
}

/// What a sweep case found, if anything: one `HELD` line per segment in
/// which the robot did less than a quarter of what was asked, with whether
/// the bumper shell was pushed (if not, a firmware could not know why), the
/// stall share of each wheel, the share of the time each wheel had no
/// load, and the hardest sideways contact at the end.
fn sweep_case(spec: &crate::sil::native::SceneSpec, ground: &Arc<Ground>, start: [f64; 3]) -> Option<String> {
    let mut run = Run::new(spec, ground, start);
    let mut out = Vec::new();
    for (index, (seconds, left, right)) in SWEEP.into_iter().enumerate() {
        let from = run.pose(start);
        let ticks = (seconds / 0.1_f64).round() as usize;
        let (mut still, mut air) = ([0usize; 2], [0usize; 2]);
        let mut pressed = false;
        for _ in 0..ticks {
            run.drive(0.1, left, right);
            let rim = run.rim();
            let s = run.dynamics.state();
            pressed |= s.bumper < -0.001;
            for i in 0..2 {
                still[i] += (rim[i].abs() < 0.02) as usize;
                air[i] += (s.wheels[i].load < 0.3) as usize;
            }
        }
        let to = run.pose(start);
        // Commanded distance or angle, over the last part of the segment's
        // start-up (the PI takes about 0.2 s).
        let asked = if left == right {
            (left * (seconds - 0.2)).abs()
        } else {
            ((right - left) / (2.0 * run.half_track) * (seconds - 0.2)).abs()
        };
        let did = if left == right { (to[0] - from[0]).hypot(to[1] - from[1]) } else { (to[2] - from[2]).abs() };
        if did >= asked / 4.0 {
            continue;
        }
        let robot = robot::active();
        let (sn, cs) = start[2].sin_cos();
        let side = run
            .dynamics
            .contact_points()
            .into_iter()
            .filter(|c| c.normal[2].abs() < 0.7 && c.force > 0.3)
            .max_by(|a, b| a.force.total_cmp(&b.force))
            .map_or("none".to_string(), |c| {
                format!(
                    "{} {:.1}N at {:.3} {:.3} {:+.4}",
                    robot.model.links[c.link].name,
                    c.force,
                    start[0] + cs * c.at[0] - sn * c.at[1],
                    start[1] + sn * c.at[0] + cs * c.at[1],
                    c.at[2]
                )
            });
        out.push(format!(
            "HELD start {:.3} {:.3} {:.3} seg={index} did={:.2} bumper={pressed} still={:.2?} air={:.2?} side: {side}",
            start[0],
            start[1],
            start[2],
            did / asked,
            still.map(|n| n as f64 / ticks as f64),
            air.map(|n| n as f64 / ticks as f64)
        ));
    }
    (!out.is_empty()).then(|| out.join("\n"))
}

/// Whether the footprint lies under or inside an obstacle: a hollow block
/// (a bed, a cabinet) passes the clearance test from within. A ray from
/// below the floor upwards meets a face of the obstacle layer before the
/// robot's top.
fn inside(mesh: &MeshScene, [x, y]: [f64; 2]) -> bool {
    let Some(walls) = mesh.walls.as_ref() else { return false };
    let r = 0.9 * robot::active().radius;
    std::iter::once([0.0, 0.0])
        .chain((0..8).map(|k| (k as f64 * PI / 4.0).sin_cos()).map(|(s, c)| [r * c, r * s]))
        .any(|[dx, dy]| {
            mesh.floor_height(x + dx, y + dy).is_some_and(|z| {
                let ray = rapier3d_f64::parry::query::Ray::new([x + dx, y + dy, z - 0.05].into(), [0.0, 0.0, 1.0].into());
                rapier3d_f64::parry::query::RayCast::cast_local_ray(&**walls, &ray, 0.15, false).is_some()
            })
        })
}

/// Whether the floor under or just round the robot has anything more than
/// 4 mm above or below its neighbourhood: a step, a rug, a mat, a hole.
fn uneven(mesh: &MeshScene, [x, y]: [f64; 2]) -> bool {
    let radius = robot::active().radius + 0.03;
    if !mesh.clear(x, y, radius, [0.004, 0.02]) {
        return true;
    }
    (0..16).any(|k| {
        let (sn, cs) = (k as f64 * PI / 8.0).sin_cos();
        let z: Vec<_> = (0..=5).filter_map(|i| mesh.floor_height(x + cs * radius * i as f64 / 5.0, y + sn * radius * i as f64 / 5.0)).collect();
        z.windows(2).any(|w| (w[1] - w[0]).abs() > 0.004)
    })
}

#[cfg(target_os = "macos")]
#[test]
#[ignore = "reads the local scene named by SWEEPERSIM_WHEEL_SCENE"]
fn wheel_probe() {
    let path = std::path::PathBuf::from(std::env::var_os("SWEEPERSIM_WHEEL_SCENE").expect("SWEEPERSIM_WHEEL_SCENE"));
    let command = crate::scene::json::scene_file(&path).unwrap();
    let spec = crate::sil::native::SceneSpec::parse(&command).unwrap();
    let robot = robot::active();
    let ground = Ground::load_for(&spec.ground, spec.width, spec.height, spec.cell, &spec.grid, spec.start, robot)
        .unwrap()
        .expect("a scene with ground");
    if let Ok(routes) = std::env::var("SWEEPERSIM_WHEEL_ROUTES") {
        for row in std::fs::read_to_string(routes).unwrap().lines().filter(|l| !l.trim().is_empty() && !l.starts_with('#')) {
            let (name, rest) = row.split_once(' ').unwrap();
            let v: Vec<f64> = rest.split_whitespace().map(|s| s.parse().unwrap()).collect();
            let start = [v[0], v[1], v[2]];
            let mut run = Run::new(&spec, &ground, start);
            println!("== {name}\n  start {}\n{}", run.line(start), run.contacts(start));
            for segment in v[3..].chunks(3) {
                let ticks = (segment[0] / 0.25).round() as usize;
                for _ in 0..ticks {
                    run.drive(0.25, segment[1], segment[2]);
                    println!("  cmd {:+.2} {:+.2} {}", segment[1], segment[2], run.line(start));
                }
                println!("{}", run.contacts(start));
            }
        }
    }
    if let Ok(sweep) = std::env::var("SWEEPERSIM_WHEEL_SWEEP") {
        let v: Vec<f64> = sweep.split_whitespace().map(|s| s.parse().unwrap()).collect();
        let [x0, y0, x1, y1, step, headings] = v[..] else { panic!("SWEEPERSIM_WHEEL_SWEEP") };
        let band = lidar::body_band(&robot.model);
        let shell = robot.shell([0.0; 3]);
        let mesh = ground.mesh.as_ref().expect("a mesh");
        let relief_only = std::env::var_os("SWEEPERSIM_WHEEL_RELIEF").is_some();
        let mut cases = Vec::new();
        let mut rejected = 0;
        for j in 0..=((y1 - y0) / step) as usize {
            for i in 0..=((x1 - x0) / step) as usize {
                let (x, y) = (x0 + i as f64 * step, y0 + j as f64 * step);
                for k in 0..headings as usize {
                    let yaw = k as f64 * 2.0 * PI / headings;
                    let c = [x + shell[0] * yaw.cos(), y + shell[0] * yaw.sin()];
                    // Obstacles only (the floor's own relief is what is probed),
                    // inside the mapped free space.
                    let cell = spec.grid.as_bytes().get((c[1] / spec.cell) as usize * spec.width + (c[0] / spec.cell) as usize);
                    let low = [0.022, band[1]];
                    let free = cell.is_some_and(|&c| c != b'#' && c != b'?') && mesh.clear(c[0], c[1], robot.radius, low);
                    if free && !inside(mesh, c) && (!relief_only || uneven(mesh, c)) {
                        cases.push([x, y, yaw]);
                    } else {
                        rejected += 1;
                    }
                }
            }
        }
        println!("sweep: {} cases, {rejected} poses rejected", cases.len());
        let threads = std::env::var("SWEEPERSIM_WHEEL_THREADS").ok().and_then(|s| s.parse().ok()).unwrap_or(3usize);
        let next = std::sync::atomic::AtomicUsize::new(0);
        let found = std::sync::Mutex::new(Vec::new());
        std::thread::scope(|scope| {
            for _ in 0..threads {
                scope.spawn(|| loop {
                    let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    let Some(&start) = cases.get(i) else { break };
                    if let Some(report) = sweep_case(&spec, &ground, start) {
                        println!("{report}");
                        found.lock().unwrap().push(i);
                    }
                });
            }
        });
        println!("sweep: {} cases with a held segment of {}", found.lock().unwrap().len(), cases.len());
    }
}

/// The top and the four sides of a box, wound outwards, as floor triangles.
fn slab([x0, x1]: [f64; 2], [y0, y1]: [f64; 2], [z0, z1]: [f64; 2]) -> Vec<[f64; 9]> {
    let quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| {
        [[a, b, c], [a, c, d]].map(|t| [t[0][0], t[0][1], t[0][2], t[1][0], t[1][1], t[1][2], t[2][0], t[2][1], t[2][2]])
    };
    [
        quad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]),
        quad([x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1]),
        quad([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]),
        quad([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]),
        quad([x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1]),
    ]
    .concat()
}

/// Drives at 0.2 m/s for 4 s into a slab of floor whose near edge is 2.5 cm
/// ahead of the castor. Returns the distance covered and whether the bumper
/// shell was ever pushed.
fn into_slab(z: [f64; 2]) -> (f64, bool) {
    let mut floor = vec![[-2., -2., 0., 2., -2., 0., 2., 2., 0.], [-2., -2., 0., 2., 2., 0., -2., 2., 0.]];
    floor.extend(slab([0.17, 1.5], [-1., 1.], z));
    let mesh = MeshScene::new(patch(&floor), None, None);
    let mut run = Run::on(&mesh, rapier3d_f64::prelude::Pose::IDENTITY, None, &[]);
    run.settle();
    let mut pressed = false;
    for _ in 0..40 {
        run.drive(0.1, 0.2, 0.2);
        pressed |= run.dynamics.state().bumper < -0.001;
    }
    (run.dynamics.state().axle[0], pressed)
}

/// A bath mat modelled level over a floor that falls away to a drain stands
/// 13 mm above it: higher than the castor roller's axle, under the bumper
/// shell. The robot is held and nothing tells its firmware. The same 8 mm
/// mat lying on the floor is driven over.
#[test]
fn a_mat_floating_over_the_floor_holds_the_castor_unseen() {
    let (held, pressed) = into_slab([0.005, 0.013]);
    assert!(held < 0.06 && !pressed, "floating mat: {held} m, bumper {pressed}");
    let (crossed, _) = into_slab([-0.001, 0.008]);
    assert!(crossed > 0.5, "seated mat: {crossed} m");
}

/// Across the bath mat of the default scene: west along its near edge, a
/// quarter turn right onto it, forward. A scene whose mat stands proud of
/// the floor holds the robot here.
#[cfg(target_os = "macos")]
#[test]
fn the_default_scene_bath_mat_is_crossed() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/default/house.json");
    let command = crate::scene::json::scene_file(&path).unwrap();
    let spec = crate::sil::native::SceneSpec::parse(&command).unwrap();
    let ground = Ground::load_for(&spec.ground, spec.width, spec.height, spec.cell, &spec.grid, spec.start, robot::active())
        .unwrap()
        .expect("a scene with ground");
    let start = [1.6953, 11.5049, 3.162];
    let mut run = Run::new(&spec, &ground, start);
    for (seconds, left, right) in [(1.0, 0.27, 0.27), (1.15, 0.19, -0.19), (4.0, 0.2, 0.2)] {
        run.drive(seconds, left, right);
    }
    let [x, y, _] = run.pose(start);
    assert!(y > 11.75, "held at the mat's edge: x {x:.3} y {y:.3}");
}
