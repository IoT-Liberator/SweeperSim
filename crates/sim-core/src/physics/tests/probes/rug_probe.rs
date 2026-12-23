// SPDX-License-Identifier: Apache-2.0
// Rug measurements, test only, a child module `rug` of `step_probe`: the whole
// robot at a rigid rug's edge on synthetic mesh floors, the bench's PI on
// each rim speed separately, no firmware; the rug of the floor's friction
// or of its own (a floor region, `Dynamics::set_floor_regions`). Ignored
// test `rug_probe` writes to `SWEEPERSIM_RUG_PROBE`: `robot-summary.csv` and
// `robot/*.csv` (100 Hz: pose, attitude, IMU at its place, the feature
// contacts of each part).
// `SWEEPERSIM_RUG_ONLY` runs the cases whose label contains one of its
// comma-separated parts.
use super::*;
use crate::physics::dynamics::rug_rig::{prism, rug_profile};

/// A rug's whole cross-section: `width` from its near edge, both top
/// corners rounded with `radius`.
fn slab(height: f64, width: f64, radius: f64) -> Vec<[f64; 2]> {
    let near = rug_profile(height, width, radius);
    // Mirror the near edge's rounding at the far edge.
    let mut p: Vec<[f64; 2]> = vec![[0.0, 0.0], [width, 0.0]];
    let arc: Vec<[f64; 2]> = near.iter().skip(3).copied().collect();
    p.extend(arc.iter().rev().map(|&[u, z]| [width - u, z]));
    p.extend(arc.iter().copied());
    p.dedup();
    p
}

#[derive(Clone)]
pub(super) struct RugCase {
    pub label: String,
    /// Edge normal from the heading, rad; rug width (m), height, top
    /// corner radius; the edge's line `ahead` m along the heading.
    pub angle: f64,
    pub width: f64,
    pub height: f64,
    pub radius: f64,
    pub ahead: f64,
    /// Floor boards across the heading of this pitch and gap (m), or a
    /// smooth floor.
    pub boards: Option<(f64, f64)>,
    /// The rug's own friction (top and risers), or the floor's.
    pub mu: Option<f64>,
    /// Left and right rim speeds until a feature contact, then these
    /// after it (both for `seconds` in all).
    pub approach: [f64; 2],
    pub then: Option<[f64; 2]>,
    pub seconds: f64,
}

pub(super) struct RugDone {
    pub summary: String,
    pub trace: String,
}

fn floor_rows(case: &RugCase, c: [f64; 2]) -> (Vec<[f64; 9]>, std::ops::Range<u32>) {
    let mut rows = Vec::new();
    match case.boards {
        None => prism(&mut rows, c, case.angle, &[[-L, -0.3], [L, -0.3], [L, 0.0], [-L, 0.0]], [-L, L]),
        Some((pitch, gap)) => {
            // Boards 10 mm thick across the heading, on a sub-floor.
            prism(&mut rows, c, case.angle, &[[-L, -0.3], [L, -0.3], [L, -0.01], [-L, -0.01]], [-L, L]);
            let n = (2.0 * L / pitch) as i64;
            for i in -n / 2..n / 2 {
                let u0 = i as f64 * pitch + gap / 2.0;
                let u1 = (i + 1) as f64 * pitch - gap / 2.0;
                prism(&mut rows, c, case.angle, &[[u0, -0.01], [u1, -0.01], [u1, 0.0], [u0, 0.0]], [-L, L]);
            }
        }
    }
    let first = rows.len() as u32;
    prism(&mut rows, c, case.angle, &slab(case.height, case.width, case.radius), [-L, L]);
    let end = rows.len() as u32;
    (rows, first..end)
}

pub(super) fn simulate_rug(case: &RugCase) -> RugDone {
    let model = &robot::active().model;
    let groups: Vec<usize> = model.links.iter().map(|l| group_of(&l.name)).collect();
    let mut r = Rig::new();
    r.w.noise = imu_noise(false, false);
    let grid = ".".repeat(GRID.0 * GRID.1);
    let start = [START[0], START[1], 0.0];
    let (sth, cth) = case.angle.sin_cos();
    let c = [START[0] + case.ahead, START[1]];
    let (rows, rug) = floor_rows(case, c);
    let scan = lidar::Lidar::new(GRID.0, GRID.1, GRID.2, &grid, start, 0, [0.0; 3]).unwrap();
    let mesh = MeshScene::new(patch(&rows), None, None);
    let scan = scan.attach_ground(Some(Arc::new(Ground { mesh: Some(Arc::new(mesh)), relief: None, regions: Vec::new() }))).unwrap();
    r.w.handle(Request::LoadLidar(Box::new(scan)));
    if let Some(mu) = case.mu {
        r.w.dynamics.set_floor_regions(&rug.map(|t| (t, mu)).collect::<Vec<_>>());
    }
    r.run_duty(0.5, [0.0; 2]);
    let origin = r.w.dynamics.state().axle;
    let d = case.ahead;
    let mut text = String::from(
        "t,x,y,z,roll,pitch,yaw,rim_l,rim_r,v,ax,ay,az,gx,gy,gz,\
         castor_up,castor_side,castor_nu,castor_nz,wl_up,wl_side,wl_nu,wl_nz,wr_up,wr_side,wr_nu,wr_nz,bumper,chassis\n",
    );
    let mut command = case.approach;
    let mut switched = None::<f64>;
    let mut first = None::<f64>;
    let mut held = 0.0;
    let (mut pitch_max, mut pitch_min, mut roll_max) = (0.0_f64, 0.0_f64, 0.0_f64);
    let mut peaks = [[0.0_f64; 2]; 5];
    let mut on_rug = None::<f64>;
    let mut last_samples = 0;
    let steps = (case.seconds / 0.0025).round() as usize;
    let mut rim_avg = [0.0; 2];
    for step in 0..steps {
        let t = (step + 1) as f64 * 0.0025;
        // The bench's PI, each wheel on its own target.
        let rim = r.rim();
        let mut duty = [0.0; 2];
        for i in 0..2 {
            let err = command[i] - rim[i];
            r.integ[i] = (r.integ[i] + 0.03 * err).clamp(-1.0, 1.0);
            duty[i] = (r.integ[i] + 0.8 * err).clamp(-1.0, 1.0);
        }
        r.span(duty);
        let s = *r.w.dynamics.state();
        // Feature contacts per group: up force, side force, force-weighted
        // normal along the rug's normal and vertical.
        let mut g = [[0.0_f64; 4]; 6];
        for cp in r.w.dynamics.contact_points() {
            if !(cp.force > 0.0) {
                continue;
            }
            let pz = cp.at[2];
            let nz = cp.normal[2];
            let pu = (cp.at[0] - origin[0] - d) * cth + (cp.at[1] - origin[1]) * sth;
            // On the rug or against a riser, not on the floor beside it.
            if !(pz > 0.0008 || nz < 0.7) {
                continue;
            }
            let _ = pu;
            let a = &mut g[groups[cp.link]];
            a[usize::from(nz < 0.7)] += cp.force;
            a[2] += cp.force * (cp.normal[0] * cth + cp.normal[1] * sth);
            a[3] += cp.force * nz;
        }
        if first.is_none() && g.iter().take(5).any(|a| a[1] > 0.5) {
            first = Some(t);
        }
        if switched.is_none() {
            if let (Some(then), Some(_)) = (case.then, first) {
                command = then;
                switched = Some(t);
            }
        }
        // Held: a wheel asked to turn while the axle and the heading stay.
        let speed = s.velocity[0].hypot(s.velocity[1]);
        let asked = command[0].abs().max(command[1].abs());
        if asked > 0.01 && speed < 0.005 && s.angular_velocity[2].abs() < 0.02 && first.is_some() {
            held += 0.0025;
        }
        pitch_max = pitch_max.max(-s.attitude[1]);
        pitch_min = pitch_min.min(-s.attitude[1]);
        roll_max = roll_max.max(s.attitude[0].abs());
        for k in 0..5 {
            peaks[k][0] = peaks[k][0].max(g[k][0] + g[k][1]);
            peaks[k][1] = peaks[k][1].max(g[k][1]);
        }
        rim_avg = [rim_avg[0] + rim[0] / steps as f64, rim_avg[1] + rim[1] / steps as f64];
        // All three supports above the rug's middle height, inside it.
        let x = s.axle[0] - origin[0];
        let y = s.axle[1] - origin[1];
        let u = (x - d) * cth + y * sth;
        if on_rug.is_none() && u > 0.2 && u < case.width - 0.2 && s.origin[2] > case.height * 0.5 {
            on_rug = Some(t);
        }
        if r.samples.len() > last_samples {
            last_samples = r.samples.len();
            let sample = r.samples.last().unwrap();
            let n = |a: &[f64; 4], k: usize| if a[0] + a[1] > 0.0 { a[k] / (a[0] + a[1]) } else { 0.0 };
            text.push_str(&format!(
                "{:.4},{:.5},{:.5},{:.6},{:.6},{:.6},{:.6},{:.4},{:.4},{:.4},{:.5},{:.5},{:.5},{:.6},{:.6},{:.6},\
                 {:.2},{:.2},{:.3},{:.3},{:.2},{:.2},{:.3},{:.3},{:.2},{:.2},{:.3},{:.3},{:.2},{:.2}\n",
                t,
                x,
                y,
                s.origin[2],
                s.attitude[0],
                -s.attitude[1],
                s.attitude[2],
                rim[0],
                rim[1],
                s.velocity[0] * s.attitude[2].cos() + s.velocity[1] * s.attitude[2].sin(),
                sample.accel[0],
                sample.accel[1],
                sample.accel[2],
                sample.gyro[0],
                sample.gyro[1],
                sample.gyro[2],
                g[0][0],
                g[0][1],
                n(&g[0], 2),
                n(&g[0], 3),
                g[1][0],
                g[1][1],
                n(&g[1], 2),
                n(&g[1], 3),
                g[2][0],
                g[2][1],
                n(&g[2], 2),
                n(&g[2], 3),
                g[3][0] + g[3][1],
                g[4][0] + g[4][1],
            ));
        }
    }
    let s = *r.w.dynamics.state();
    let x = s.axle[0] - origin[0];
    let y = s.axle[1] - origin[1];
    let summary = format!(
        "{},{:.1},{},{:.4},{},{},{:.2},{:.2},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.1},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2}",
        case.label,
        case.angle.to_degrees(),
        case.mu.map_or(String::from("floor"), |mu| format!("{mu:.2}")),
        case.radius,
        first.map_or(String::from("-"), |t| format!("{t:.3}")),
        on_rug.map_or(String::from("-"), |t| format!("{t:.3}")),
        held,
        case.seconds,
        x,
        y,
        (s.attitude[2]).to_degrees(),
        pitch_max.to_degrees(),
        pitch_min.to_degrees(),
        roll_max.to_degrees(),
        ((x - d) * cth + y * sth) * 1e3,
        rim_avg[0] * 1e3,
        peaks[0][0],
        peaks[0][1],
        peaks[1][0],
        peaks[1][1],
        peaks[2][0],
        peaks[2][1],
        peaks[3][0],
        peaks[4][0],
        rim_avg[1] * 1e3,
        switched.unwrap_or(f64::NAN),
    );
    RugDone { summary, trace: text }
}

pub(super) const RUG_HEADER: &str = "label,angle_deg,rug_mu,radius,t_first_side,t_on_rug,held_s,seconds,end_x,end_y,end_yaw_deg,nose_up_max_deg,nose_down_max_deg,roll_max_deg,end_u_mm,rim_l_mean_mm_s,castor_peak,castor_side,wl_peak,wl_side,wr_peak,wr_side,bumper_peak,chassis_peak,rim_r_mean_mm_s,t_switch";

fn rug_cases() -> Vec<RugCase> {
    let mut out = Vec::new();
    let h = 0.007;
    let real = 0.3046;
    let case = |label: String, angle: f64, width: f64, height: f64, radius: f64, ahead: f64| RugCase {
        label,
        angle,
        width,
        height,
        radius,
        ahead,
        boards: None,
        mu: None,
        approach: [real, real],
        then: None,
        seconds: (0.6 + 1.0 / angle.cos() + 0.6) / real + 1.0,
    };
    // Crossing a 1 m rug up and down at the speed of the real lanes.
    for &angle in &[0.0, 20.0, 45.0] {
        for (edge, radius) in [("square", 0.0), ("round", h / 2.0)] {
            for (floor, boards) in [("smooth", None), ("boards", Some((0.15, 0.0017)))] {
                if floor == "boards" && !(angle == 0.0 && edge == "square") {
                    continue;
                }
                let label = format!("cross-a{angle}-rigid-{edge}-{floor}");
                out.push(RugCase { boards, ..case(label, f64::to_radians(angle), 1.0, h, radius, 0.6) });
            }
        }
    }
    // For comparison with measured crossings: thickness, edge radius and
    // the angle between heading and the edge's normal, up and down at the
    // lanes' speed.
    for &height in &[0.005, 0.007, 0.009, 0.011, 0.013] {
        for &radius in &[0.0, 0.002, 0.0035, 0.005] {
            for &angle in &[0.0, 15.0, 30.0] {
                // The full grid at the scene's 7 mm; other thicknesses at 15°.
                if height != 0.007 && angle != 15.0 {
                    continue;
                }
                let label = format!("calib-h{}-r{}-a{angle}", height * 1e3, radius * 1e3);
                out.push(case(label, f64::to_radians(angle), 1.0, height, radius, 0.6));
            }
        }
    }
    // Beside the edge at a small angle to it: driven towards it until a
    // part meets its riser, then the firmware's stall command or a curve.
    for &phi in &[5.0, 10.0, 20.0, 30.0, 40.0] {
        for (edge, radius) in [("rigid", 0.0), ("rigid-round", h / 2.0)] {
            let theta = f64::to_radians(90.0 - phi);
            for (name, approach, then) in [
                ("rug-wheel", [0.15, 0.15], Some([0.06, 0.0])),
                ("floor-wheel", [0.15, 0.15], Some([0.0, 0.06])),
                ("curve-in", [0.06, 0.22], None),
                ("curve-out", [0.22, 0.06], Some([0.22, 0.06])),
                ("straight", [real, real], None),
            ] {
                let label = format!("edge-phi{phi}-{edge}-{name}");
                let ahead = 0.25 / theta.cos().max(0.05);
                out.push(RugCase { approach, then, seconds: 30.0, ..case(label, theta, 2.0, h, radius, ahead) });
            }
        }
    }
    // The rug of its own friction (top and risers) on a floor of the
    // model's first surface: beside the edge with one wheel driven, and
    // crossing it.
    for &mu in &[0.70, 0.75, 0.80, 0.88, 0.90, 1.00] {
        for &phi in &[5.0, 10.0, 20.0, 30.0, 40.0] {
            let theta = f64::to_radians(90.0 - phi);
            for (name, then) in [("rug-wheel", [0.06, 0.0]), ("floor-wheel", [0.0, 0.06])] {
                let label = format!("fric-edge-phi{phi}-mu{mu:.2}-{name}");
                let ahead = 0.25 / theta.cos().max(0.05);
                out.push(RugCase {
                    mu: Some(mu),
                    approach: [0.15, 0.15],
                    then: Some(then),
                    seconds: 30.0,
                    ..case(label, theta, 2.0, h, 0.0, ahead)
                });
            }
        }
        for &angle in &[0.0, 15.0, 30.0] {
            let label = format!("calib-h7-r0-a{angle}-mu{mu:.2}");
            out.push(RugCase { mu: Some(mu), ..case(label, f64::to_radians(angle), 1.0, h, 0.0, 0.6) });
        }
    }
    out
}

#[test]
#[ignore = "rug experiment: writes the cases to the directory named by SWEEPERSIM_RUG_PROBE"]
fn rug_probe() {
    let dir = std::path::PathBuf::from(std::env::var_os("SWEEPERSIM_RUG_PROBE").expect("SWEEPERSIM_RUG_PROBE"));
    std::fs::create_dir_all(dir.join("robot")).unwrap();
    let threads: usize = std::env::var("SWEEPERSIM_STEP_THREADS").ok().and_then(|s| s.parse().ok()).unwrap_or(3);
    let only: Option<Vec<String>> = std::env::var("SWEEPERSIM_RUG_ONLY").ok().map(|s| s.split(',').map(String::from).collect());
    let cases: Vec<RugCase> = rug_cases()
        .into_iter()
        .filter(|c| only.as_ref().is_none_or(|parts| parts.iter().any(|p| c.label.contains(p.as_str()))))
        .collect();
    let next = std::sync::atomic::AtomicUsize::new(0);
    let results: Vec<std::sync::Mutex<Option<RugDone>>> = cases.iter().map(|_| std::sync::Mutex::new(None)).collect();
    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                let Some(case) = cases.get(i) else { break };
                *results[i].lock().unwrap() = Some(simulate_rug(case));
            });
        }
    });
    let mut summary = format!("{RUG_HEADER}\n");
    for (case, result) in cases.iter().zip(&results) {
        let done = result.lock().unwrap().take().unwrap();
        summary.push_str(&done.summary);
        summary.push('\n');
        std::fs::write(dir.join("robot").join(format!("{}.csv", case.label)), done.trace).unwrap();
    }
    std::fs::write(dir.join("robot-summary.csv"), summary).unwrap();
}
