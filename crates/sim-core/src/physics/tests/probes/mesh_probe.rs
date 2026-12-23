// SPDX-License-Identifier: Apache-2.0
// Mechanical probes of scenes with geometry, a child module of `physics::tests`.
// Ignored: they read local files. `SWEEPERSIM_PROBE` names a directory holding a
// `ground-probe` file:
//
//     routes ROUTES
//     scene LABEL SCENE.json
//     scene LABEL SCENE.json
//
// paths relative to that directory. Each line of ROUTES is `NAME W H CELL X
// Y YAW SECONDS SPEED`: the scene's grid size and cell (checked), the start
// pose in map metres and radians, how long to drive and the rim speed asked
// of both wheels, m/s. Every route runs in every scene; `NAME-LABEL.csv`
// goes to the directory.
//
// One wheel at a time (a firmware's stall command, say): a route may give
// the right wheel's rim speed after SPEED (then SPEED is the left wheel's)
// and more segments of `SECONDS LEFT RIGHT` after it; such a route writes
// `NAME-LABEL-contacts.csv` (10 Hz: each part's contacts off the level
// floor).
// Some of the probes run on macOS only; their helpers are unused elsewhere.
#![cfg_attr(not(target_os = "macos"), allow(dead_code, unused_imports))]
use super::*;

#[cfg(target_os = "macos")]
#[test]
#[ignore = "reads the local probe directory named by SWEEPERSIM_PROBE"]
fn mesh_probe() {
    let dir = std::path::PathBuf::from(std::env::var_os("SWEEPERSIM_PROBE").expect("SWEEPERSIM_PROBE"));
    let manifest = std::fs::read_to_string(dir.join("ground-probe")).expect("ground-probe");
    let mut routes = None;
    let mut scenes = Vec::new();
    for line in manifest.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')) {
        let mut words = line.splitn(3, ' ');
        match (words.next(), words.next(), words.next()) {
            (Some("routes"), Some(path), None) => routes = Some(dir.join(path)),
            (Some("scene"), Some(label), Some(path)) => scenes.push((label.to_string(), dir.join(path))),
            _ => panic!("ground-probe: {line}"),
        }
    }
    let routes = std::fs::read_to_string(routes.expect("a routes line")).unwrap();
    let robot = robot::active();
    println!("robot {}", robot.name);
    for (label, path) in &scenes {
        let command = crate::scene::json::scene_file(path).unwrap();
        let spec = crate::sil::native::SceneSpec::parse(&command).unwrap();
        // Room for the body at the scene's own start (its dock approach).
        let scan = lidar::Lidar::new(spec.width, spec.height, spec.cell, &spec.grid, spec.start, 0, [0.0; 3])
            .unwrap()
            .with_ground(&spec.ground)
            .unwrap();
        let band = lidar::body_band(&robot.model);
        let [x, y, _] = spec.start;
        let shell = robot.shell(spec.start);
        let gaps = scan.mesh_frame().map(|(mesh, _)| mesh.clearance(shell[0], shell[1], robot.radius, band));
        println!(
            "{label}: start {:?} clear={} body band {band:?} m, clearance by layer {gaps:?} (axle at x {x} y {y})",
            spec.start,
            scan.can_place(robot.shell([0.0; 3]), robot.radius)
        );
        for row in routes.lines().filter(|l| !l.trim().is_empty()) {
            let (name, values) = row.split_once(' ').unwrap();
            let v: Vec<f64> = values.split_whitespace().map(|s| s.parse().unwrap()).collect();
            assert_eq!((v[0] as usize, v[1] as usize, v[2]), (spec.width, spec.height, spec.cell), "{name}");
            let start = [v[3], v[4], v[5]];
            let scan = lidar::Lidar::new(spec.width, spec.height, spec.cell, &spec.grid, start, 0, [0.0; 3])
                .unwrap()
                .with_sensor(robot.scanner())
                .with_ground(&spec.ground)
                .unwrap();
            let clear = scan.can_place(robot.shell([0.0; 3]), robot.radius);
            let mut r = Rig::new();
            r.w.noise = imu_noise(false, false);
            r.w.handle(Request::SetEdge(spec.edge));
            r.w.handle(Request::LoadLidar(Box::new(scan)));
            let (sn, cs) = v[5].sin_cos();
            // A level ray from the axle at the optical centre's height, and
            // the scanner's own beam nearest to straight ahead from where
            // the body stands.
            let level = r.w.mesh.as_ref().map(|(mesh, _)| {
                let z = mesh.floor_height(v[3], v[4]).unwrap() + 0.088;
                mesh.ray([v[3], v[4], z], [cs, sn, 0.0], 6.0)
            });
            let scanner = r.w.lidar.as_ref().unwrap().ahead();
            println!("{name} {label} clear={clear} level={level:?} scanner=(bin {}, {:.4} m)", scanner.bin, scanner.distance);
            assert!(clear, "{name} {label}: the start overlaps the scene");
            r.run_duty(0.5, [0.0; 2]);
            let mut csv = String::from(
                "time,x,y,z,roll,pitch,yaw,rim_l,rim_r,slip_l,slip_r,bumper,cliff,trim_links,az,load_l,load_r,caster_load\n",
            );
            // Segments of (seconds, left, right); the classic route is one
            // segment with both wheels at SPEED.
            let mut segments = vec![(v[6], v[7], v.get(8).copied().unwrap_or(v[7]))];
            for chunk in v.get(9..).unwrap_or(&[]).chunks(3) {
                segments.push((chunk[0], chunk[1], chunk[2]));
            }
            let extended = v.len() > 8;
            let mut contacts_csv = String::from("time,link,force,nx,ny,nz,px,py,pz\n");
            let steps: Vec<(f64, f64)> = segments
                .iter()
                .flat_map(|&(seconds, left, right)| std::iter::repeat((left, right)).take((seconds * 400.0) as usize))
                .collect();
            for (i, &(left, right)) in steps.iter().enumerate() {
                let i = i + 1;
                if left == right {
                    r.run_pi(0.0025, left, 0.0);
                } else {
                    r.run_pi(0.0025, (left + right) / 2.0, (right - left) / (2.0 * r.half_track));
                }
                if extended && i % 40 == 0 {
                    for cp in r.w.dynamics.contact_points() {
                        if cp.force > 0.05 && (cp.normal[2] < 0.95 || cp.at[2] > 0.0008) {
                            let (sn, cs) = v[5].sin_cos();
                            contacts_csv.push_str(&format!(
                                "{},{},{:.2},{:.3},{:.3},{:.3},{:.4},{:.4},{:.4}\n",
                                i as f64 / 400.0,
                                robot.model.links[cp.link].name,
                                cp.force,
                                cs * cp.normal[0] - sn * cp.normal[1],
                                sn * cp.normal[0] + cs * cp.normal[1],
                                cp.normal[2],
                                v[3] + cs * cp.at[0] - sn * cp.at[1],
                                v[4] + sn * cp.at[0] + cs * cp.at[1],
                                cp.at[2]
                            ));
                        }
                    }
                }
                let s = r.w.dynamics.state();
                let [u, b, z] = s.axle;
                assert!(u.is_finite() && b.is_finite() && z.is_finite());
                let contacts = r
                    .w
                    .dynamics
                    .trim_contacts()
                    .iter()
                    .map(|&i| robot.model.links[i].name.as_str())
                    .collect::<Vec<_>>()
                    .join("+");
                let [left_rim, right_rim] = r.rim();
                let [left, right] = s.wheels;
                csv.push_str(&format!(
                    "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}\n",
                    i as f64 / 400.0,
                    v[3] + cs * u - sn * b,
                    v[4] + sn * u + cs * b,
                    z,
                    s.attitude[0],
                    s.attitude[1],
                    s.attitude[2] + v[5],
                    left_rim,
                    right_rim,
                    left.slipping,
                    right.slipping,
                    -s.bumper,
                    r.w.missing,
                    contacts,
                    r.samples.last().unwrap().accel[2],
                    left.load,
                    right.load,
                    s.caster_load
                ));
            }
            let s = r.w.dynamics.state();
            let scanner = r.w.lidar.as_ref().unwrap().ahead();
            println!(
                "{name} {label} end: pitch {:.2}° roll {:.2}°, scanner=(bin {}, {:.4} m)",
                s.attitude[1].to_degrees(),
                s.attitude[0].to_degrees(),
                scanner.bin,
                scanner.distance
            );
            std::fs::write(dir.join(format!("{name}-{label}.csv")), csv).unwrap();
            if extended {
                std::fs::write(dir.join(format!("{name}-{label}-contacts.csv")), contacts_csv).unwrap();
            }
        }
    }
}
