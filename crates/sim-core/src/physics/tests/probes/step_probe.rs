// SPDX-License-Identifier: Apache-2.0
// Step probe, a child module of `physics::tests`: how high a small step the
// robot drives over, and what stops it. Synthetic mesh floors only, the
// rig's commanded PI drive, no firmware. Ignored: it runs some 1040 cases
// and writes files. `SWEEPERSIM_STEP_PROBE` names the output directory
// (`step-probe.csv`, `contacts-end.csv`, `traces/`); `SWEEPERSIM_STEP_THREADS`
// (default 3) the number of cases run at once; `SWEEPERSIM_STEP_ONLY`, if set,
// runs only the cases whose label contains one of its comma-separated
// parts. Every case has its own worker, so the output does not depend on
// the thread count.
//
// Frame: the world frame has the robot's axle at the origin heading +X.
// The feature's normal `n` is at `angle` from the heading; the feature
// line crosses the heading line `D` ahead of the start. `u` is the
// distance along `n` from the feature's first edge.
use super::*;

const GRID: (usize, usize, f64) = (200, 120, 0.05);
const START: [f64; 2] = [2.0, 3.0];
/// Half extent of every slab along `u` and `v`, m.
const L: f64 = 6.0;
/// Roller leading edge ahead of the axle (SDF: 0.135 + 0.0125), m.
const ROLLER_FRONT: f64 = 0.1475;
/// Wheel centres beyond the edge by this much count as over it, m.
const OVER: f64 = 0.03;
const HALF_TRACK: f64 = 0.1195;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Feat {
    /// Far floor `h` higher; far floor `h` lower; a slab of thickness `h`
    /// and 1 m; a groove of width `w` and 10 mm depth between two boards;
    /// the same boards touching; one board; a step up made of the trim layer.
    Up(f64),
    Down(f64),
    Rug(f64),
    Groove(f64),
    Closed,
    Slab,
    TrimUp(f64),
}

impl Feat {
    fn name(self) -> &'static str {
        match self {
            Feat::Up(_) => "step_up",
            Feat::Down(_) => "step_down",
            Feat::Rug(_) => "rug",
            Feat::Groove(_) => "groove",
            Feat::Closed => "groove_closed",
            Feat::Slab => "slab",
            Feat::TrimUp(_) => "step_up_trim",
        }
    }
    /// Height or width, mm.
    fn size(self) -> f64 {
        match self {
            Feat::Up(h) | Feat::Down(h) | Feat::Rug(h) | Feat::Groove(h) | Feat::TrimUp(h) => h * 1e3,
            Feat::Closed | Feat::Slab => 0.0,
        }
    }
    /// `u` of the last vertical face, which the wheels must be over.
    fn end(self) -> f64 {
        match self {
            Feat::Rug(_) => 1.0,
            Feat::Groove(w) => w,
            _ => 0.0,
        }
    }
}

/// A closed box of the feature frame, as twelve triangles wound outwards.
/// `c` is the feature's crossing point in the map, `yaw` the direction of
/// its normal.
fn cuboid(rows: &mut Vec<[f64; 9]>, c: [f64; 2], yaw: f64, u: [f64; 2], v: [f64; 2], z: [f64; 2]) {
    let (s, k) = yaw.sin_cos();
    let at = |u: f64, v: f64, z: f64| [c[0] + u * k - v * s, c[1] + u * s + v * k, z];
    let mut quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| {
        for t in [[a, b, c], [a, c, d]] {
            rows.push([t[0][0], t[0][1], t[0][2], t[1][0], t[1][1], t[1][2], t[2][0], t[2][1], t[2][2]]);
        }
    };
    let ([u0, u1], [v0, v1], [z0, z1]) = (u, v, z);
    quad(at(u1, v0, z0), at(u1, v1, z0), at(u1, v1, z1), at(u1, v0, z1)); // +u
    quad(at(u0, v0, z0), at(u0, v0, z1), at(u0, v1, z1), at(u0, v1, z0)); // -u
    quad(at(u0, v1, z0), at(u1, v1, z0), at(u1, v1, z1), at(u0, v1, z1)); // +v
    quad(at(u0, v0, z0), at(u0, v0, z1), at(u1, v0, z1), at(u1, v0, z0)); // -v
    quad(at(u0, v0, z1), at(u1, v0, z1), at(u1, v1, z1), at(u0, v1, z1)); // +z
    quad(at(u0, v0, z0), at(u0, v1, z0), at(u1, v1, z0), at(u1, v0, z0)); // -z
}

/// The floor layer and the trim layer of a feature.
fn scene(feature: Feat, c: [f64; 2], yaw: f64) -> (Vec<[f64; 9]>, Vec<[f64; 9]>) {
    let (mut floor, mut trim) = (Vec::new(), Vec::new());
    let put = |rows: &mut Vec<[f64; 9]>, u: [f64; 2], z: [f64; 2]| cuboid(rows, c, yaw, u, [-L, L], z);
    match feature {
        Feat::Up(h) => {
            put(&mut floor, [-L, 0.0], [-0.2, 0.0]);
            put(&mut floor, [0.0, L], [-0.3, h]);
        }
        Feat::Down(h) => {
            put(&mut floor, [-L, 0.0], [-0.2, 0.0]);
            put(&mut floor, [0.0, L], [-0.3, -h]);
        }
        Feat::Rug(h) => {
            put(&mut floor, [-L, L], [-0.2, 0.0]);
            put(&mut floor, [0.0, 1.0], [0.0, h]);
        }
        Feat::Groove(w) => {
            put(&mut floor, [-L, L], [-0.3, -0.01]);
            put(&mut floor, [-L, 0.0], [-0.01, 0.0]);
            put(&mut floor, [w, L], [-0.01, 0.0]);
        }
        Feat::Closed => {
            put(&mut floor, [-L, L], [-0.3, -0.01]);
            put(&mut floor, [-L, 0.0], [-0.01, 0.0]);
            put(&mut floor, [0.0, L], [-0.01, 0.0]);
        }
        Feat::Slab => {
            put(&mut floor, [-L, L], [-0.3, -0.01]);
            put(&mut floor, [-L, L], [-0.01, 0.0]);
        }
        Feat::TrimUp(h) => {
            put(&mut floor, [-L, L], [-0.2, 0.0]);
            put(&mut trim, [0.0, L], [0.0, h]);
        }
    }
    (floor, trim)
}

#[derive(Clone, Copy)]
struct Case {
    feature: Feat,
    /// Degrees between the heading and the feature's normal.
    angle: f64,
    speed: f64,
    /// Start from rest with the roller's leading edge 2 cm before the
    /// feature, instead of 1 m of run-up.
    rest: bool,
    /// Factor on the castor roller's radius (1: the shipped model).
    roller: f64,
    /// Rolling parts whose collision axis is tilted by 0.1 mrad, which
    /// the engine no longer reads as rolling: each is one rigid cylinder of
    /// the model's full width, with neither the 20 micrometre tread nor the
    /// shoulders. Test only.
    wide: Wide,
    trace: bool,
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Wide {
    No,
    Roller,
    Tyres,
    All,
}

impl Wide {
    fn roller(self) -> bool {
        matches!(self, Wide::Roller | Wide::All)
    }
    fn tyres(self) -> bool {
        matches!(self, Wide::Tyres | Wide::All)
    }
    /// Label suffix and the CSV's `roller_factor` column.
    fn tag(self) -> (&'static str, &'static str) {
        match self {
            Wide::No => ("", ""),
            Wide::Roller => ("w", "wide"),
            Wide::Tyres => ("t", "wide_tyres"),
            Wide::All => ("wt", "wide_all"),
        }
    }
}

/// Groups of links: castor roller, left wheel, right wheel, bumper,
/// chassis, anything else.
const GROUPS: [&str; 6] = ["castor", "wheel_l", "wheel_r", "bumper", "chassis", "other"];

fn group_of(name: &str) -> usize {
    match name {
        "caster_wheel" => 0,
        "wheel_left" => 1,
        "wheel_right" => 2,
        "front_bumper" => 3,
        "chassis" => 4,
        _ => 5,
    }
}

/// Force-weighted sums of the feature contacts of one group in one step:
/// up force (normal within 45 degrees of the vertical), side force,
/// and the sums of force times normal along `n`, normal height, `u`, `z`.
type Acc = [f64; 6];

struct Sample {
    t: f64,
    x: f64,
    y: f64,
    u: f64,
    wheel_u: f64,
    pitch_up: f64,
    slip_flag: bool,
    slip: Option<f64>,
    swivel: f64,
    yaw: f64,
    vf: f64,
    rim: f64,
    z: f64,
    g: [Acc; 6],
}

struct Done {
    row: String,
    ends: Vec<String>,
    trace: Option<String>,
    key: String,
    passed: bool,
    u_max: f64,
}

fn with_roller(factor: f64, wide: Wide) -> Option<robot::Model> {
    if factor == 1.0 && wide == Wide::No {
        return None;
    }
    let src = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots/s50/robot.sdf");
    let text = std::fs::read_to_string(src).unwrap();
    let r = 0.0125 * factor;
    let swap = |text: String, from: &str, to: String| {
        assert_eq!(text.matches(from).count(), 1, "{from}");
        text.replace(from, &to)
    };
    let text = swap(text, "<radius>0.0125</radius>", format!("<radius>{r}</radius>"));
    let text = swap(text, "<pose>0.135 0 0.0125 0 0 0</pose>", format!("<pose>0.135 0 {r} 0 0 0</pose>"));
    let text = swap(text, "<pose>0.144 0 0.025 0 0 0</pose>", format!("<pose>0.144 0 {} 0 0 0</pose>", 2.0 * r));
    let text = if wide.roller() {
        swap(
            text,
            "<collision name=\"roller\">\n        <pose>0 0 0 1.570796 0 0</pose>",
            "<collision name=\"roller\">\n        <pose>0 0 0 1.5709 0 0</pose>".to_string(),
        )
    } else {
        text
    };
    let text = if wide.tyres() {
        let from = "<collision name=\"tyre\">\n        <pose>0 0 0 1.570796 0 0</pose>";
        assert_eq!(text.matches(from).count(), 2, "{from}");
        text.replace(from, "<collision name=\"tyre\">\n        <pose>0 0 0 1.5709 0 0</pose>")
    } else {
        text
    };
    // Written to a temporary directory and read back, as a model file.
    let dir = std::env::temp_dir().join(format!("step-probe-{}-{factor}-{wide:?}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("roborock-s50-roller.sdf");
    std::fs::write(&path, &text).unwrap();
    let model = robot::Model::parse(&std::fs::read_to_string(&path).unwrap()).unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
    Some(model)
}

fn label(case: &Case) -> String {
    format!(
        "{}-{}mm-a{}-v{}-{}-r{}{}",
        case.feature.name(),
        case.feature.size(),
        case.angle,
        case.speed,
        if case.rest { "rest" } else { "run" },
        case.roller,
        case.wide.tag().0
    )
}

fn simulate(case: &Case, model: &robot::Model) -> Done {
    let theta = case.angle.to_radians();
    let (sth, cth) = theta.sin_cos();
    // Where the heading line meets the feature.
    let d = if case.rest { ROLLER_FRONT + 0.02 / cth } else { 1.0 };
    let groups: Vec<usize> = model.links.iter().map(|l| group_of(&l.name)).collect();

    let mut r = {
        let w = Worker::with_model(model);
        let y = |n: &str| model.joints.iter().find(|j| j.name == n).unwrap().origin[1];
        let half_track = (y("drive_left") - y("drive_right")).abs() / 2.0;
        // No IMU samples: the sample stride never comes round.
        Rig { sample_stride: u64::MAX, w, k: 0, integ: [0.0; 2], half_track, samples: Vec::new(), speed: Vec::new(), busy: false }
    };
    r.w.noise = imu_noise(false, false);
    let grid = ".".repeat(GRID.0 * GRID.1);
    let start = [START[0], START[1], 0.0];
    let (floor, trim) = scene(case.feature, [START[0] + d, START[1]], theta);
    let scan = lidar::Lidar::new(GRID.0, GRID.1, GRID.2, &grid, start, 0, [0.0; 3]).unwrap();
    let layer = |rows: &[[f64; 9]]| (!rows.is_empty()).then(|| patch(rows));
    let mesh = MeshScene::new(patch(&floor), None, layer(&trim));
    let scan = scan.attach_ground(Some(Arc::new(Ground { mesh: Some(Arc::new(mesh)), relief: None, regions: Vec::new() }))).unwrap();
    r.w.handle(Request::LoadLidar(Box::new(scan)));
    r.run_duty(0.5, [0.0; 2]);

    let end = case.feature.end();
    let pass_u = end + OVER;
    let s_pass = d + (pass_u + HALF_TRACK * sth) / cth;
    let t_limit = (s_pass / case.speed + 3.5).min(40.0);
    let mut log: Vec<Sample> = Vec::new();
    let (mut first, mut passed_at, mut stop) = (None::<usize>, None::<usize>, "timeout");
    let origin = r.w.dynamics.state().axle;
    let mut last = 0usize;
    // The lowest vertical component of a floor-level contact normal of the
    // castor and the wheels: a seam that bumps the robot tilts it.
    let mut floor_nz = 1.0f64;
    for step in 0..(t_limit / 0.0025) as usize {
        r.run_pi(0.0025, case.speed, 0.0);
        let s = *r.w.dynamics.state();
        let t = (step + 1) as f64 * 0.0025;
        let (x, y) = (s.axle[0] - origin[0], s.axle[1] - origin[1]);
        let yaw = s.attitude[2];
        let u = (x - d) * cth + y * sth;
        let wheel_u = u - HALF_TRACK * (theta - yaw).sin().abs();
        let rim = r.rim();
        let rim_mean = (rim[0] + rim[1]) / 2.0;
        let vf = s.velocity[0] * yaw.cos() + s.velocity[1] * yaw.sin();
        let mut g = [[0.0; 6]; 6];
        for cp in r.w.dynamics.contact_points() {
            if !(cp.force > 0.0) {
                continue;
            }
            let (px, py, pz) = (cp.at[0], cp.at[1], cp.at[2]);
            let pu = (px - d) * cth + py * sth;
            let nu = cp.normal[0] * cth + cp.normal[1] * sth;
            let nz = cp.normal[2];
            if !(cp.trim || pz.abs() > 0.0008 || nz < 0.7) {
                if groups[cp.link] < 3 {
                    floor_nz = floor_nz.min(nz);
                }
                continue;
            }
            let a = &mut g[groups[cp.link]];
            a[usize::from(nz < 0.7)] += cp.force;
            a[2] += cp.force * nu;
            a[3] += cp.force * nz;
            a[4] += cp.force * pu;
            a[5] += cp.force * pz;
        }
        log.push(Sample {
            t,
            x,
            y,
            u,
            wheel_u,
            pitch_up: -s.attitude[1],
            slip_flag: s.wheels[0].slipping || s.wheels[1].slipping,
            slip: (rim_mean > 0.05).then(|| (rim_mean - vf) / rim_mean),
            swivel: s.swivel,
            yaw,
            vf,
            rim: rim_mean,
            z: s.origin[2],
            g,
        });
        let i = log.len() - 1;
        if first.is_none() && log[i].g.iter().any(|a| a[0] + a[1] > 0.01) {
            first = Some(i);
        }
        if passed_at.is_none() && wheel_u >= pass_u {
            passed_at = Some(i);
        }
        last = i;
        if passed_at.is_some_and(|p| i >= p + 200) {
            stop = "passed";
            break;
        }
        // 2 s after the first feature contact: stalled when the axle moved
        // less than 1 cm; captured when it moves on but gains less than a
        // tenth of the progress across the feature that the commanded
        // speed would give (it runs along the feature).
        if let Some(f) = first {
            if i >= f + 800 && i >= 800 && passed_at.is_none() {
                let (b, q) = (&log[i - 800], &log[i]);
                if (q.x - b.x).hypot(q.y - b.y) < 0.01 {
                    stop = "stalled";
                    break;
                }
                if q.u - b.u < 0.1 * 2.0 * case.speed * cth {
                    stop = "captured";
                    break;
                }
            }
        }
    }
    let n = last + 1;
    let from = first.unwrap_or(n);
    let u_max = log.iter().map(|s| s.u).fold(f64::MIN, f64::max);
    let g_first: Vec<Option<f64>> = (0..6)
        .map(|k| log.iter().find(|s| s.g[k][0] + s.g[k][1] > 0.01).map(|s| s.t))
        .collect();
    let peak = |k: usize, side: bool| {
        log.iter().map(|s| if side { s.g[k][1] } else { s.g[k][0] + s.g[k][1] }).fold(0.0, f64::max)
    };
    let mut order: Vec<(f64, usize)> = g_first.iter().enumerate().filter_map(|(k, t)| t.map(|t| (t, k))).collect();
    order.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let order = order.iter().map(|(t, k)| format!("{}@{:.3}", GROUPS[*k], t)).collect::<Vec<_>>().join(">");
    let window = &log[from.min(n)..n];
    let slip_share = if window.is_empty() { 0.0 } else { window.iter().filter(|s| s.slip_flag).count() as f64 / window.len() as f64 };
    let slip_max = window.iter().filter_map(|s| s.slip).fold(0.0, f64::max);
    let nose_up = log.iter().map(|s| s.pitch_up).fold(f64::MIN, f64::max).to_degrees();
    let nose_down = log.iter().map(|s| s.pitch_up).fold(f64::MAX, f64::min).to_degrees();
    let tail = &log[n.saturating_sub(100)..n];
    let v_final = tail.iter().map(|s| s.vf).sum::<f64>() / tail.len() as f64;
    let rim_final = tail.iter().map(|s| s.rim).sum::<f64>() / tail.len() as f64;
    let swivel_max = log.iter().map(|s| s.swivel.abs()).fold(0.0, f64::max).to_degrees();
    let yaw_change = (log[last].yaw - log[0].yaw).to_degrees();
    let v_contact = first.map_or(f64::NAN, |f| log[f].vf);
    let label = label(case);
    let mut row = format!(
        "{},{},{},{},{},{},{},{},{:.2},{:.2},{},{:.3},{},{:.2},{:.2},{:.3},{:.3},{:.4},{:.4},{:.2},{:.1},{:.3},{:.5}",
        label,
        case.feature.name(),
        case.feature.size(),
        case.angle,
        case.speed,
        if case.rest { "rest" } else { "run" },
        if case.wide == Wide::No { case.roller.to_string() } else { case.wide.tag().1.to_string() },
        u8::from(passed_at.is_some()),
        u_max * 1e3,
        log[last].u * 1e3,
        passed_at.map_or(String::from("-"), |p| format!("{:.3}", log[p].t)),
        log[last].t,
        stop,
        nose_up,
        nose_down,
        slip_max,
        slip_share,
        v_final,
        rim_final,
        yaw_change,
        swivel_max,
        v_contact,
        floor_nz,
    );
    for k in 0..5 {
        row.push_str(&format!(
            ",{},{:.2},{:.2}",
            g_first[k].map_or(String::from("-"), |t| format!("{t:.3}")),
            peak(k, false),
            peak(k, true)
        ));
    }
    row.push_str(&format!(",{order}"));

    // The last second: what each group is doing to the feature.
    let tail = &log[n.saturating_sub(400)..n];
    let mut ends = Vec::new();
    for k in 0..6 {
        let mut a = [0.0; 6];
        for s in tail {
            for i in 0..6 {
                a[i] += s.g[k][i] / tail.len() as f64;
            }
        }
        let w = a[0] + a[1];
        if w > 0.01 {
            ends.push(format!(
                "{label},{},{:.2},{:.2},{:.3},{:.3},{:.1},{:.1}",
                GROUPS[k],
                a[0],
                a[1],
                a[2] / w,
                a[3] / w,
                a[4] / w * 1e3,
                a[5] / w * 1e3
            ));
        }
    }
    let trace = case.trace.then(|| {
        let mut text = String::from(
            "t,u_axle_mm,wheel_u_mm,vf,rim,pitch_up_deg,swivel_deg,yaw_deg,z_mm,slip,castor_up,castor_side,castor_nu,castor_nz,castor_u_mm,castor_z_mm,wheels_up,wheels_side,bumper,chassis\n",
        );
        for s in log.iter().step_by(4) {
            let c = &s.g[0];
            let w = c[0] + c[1];
            let f = |k: usize| s.g[k][0] + s.g[k][1];
            text.push_str(&format!(
                "{:.4},{:.2},{:.2},{:.4},{:.4},{:.3},{:.2},{:.3},{:.3},{},{:.2},{:.2},{:.3},{:.3},{:.1},{:.1},{:.2},{:.2},{:.2},{:.2}\n",
                s.t,
                s.u * 1e3,
                s.wheel_u * 1e3,
                s.vf,
                s.rim,
                s.pitch_up.to_degrees(),
                s.swivel.to_degrees(),
                s.yaw.to_degrees(),
                s.z * 1e3,
                u8::from(s.slip_flag),
                c[0],
                c[1],
                if w > 0.0 { c[2] / w } else { 0.0 },
                if w > 0.0 { c[3] / w } else { 0.0 },
                if w > 0.0 { c[4] / w * 1e3 } else { 0.0 },
                if w > 0.0 { c[5] / w * 1e3 } else { 0.0 },
                f(1) + f(2),
                s.g[1][1] + s.g[2][1],
                f(3),
                f(4)
            ));
        }
        text
    });
    Done { row, ends, trace, key: label, passed: passed_at.is_some(), u_max }
}

const HEIGHTS: [f64; 10] = [2.0, 4.0, 5.0, 6.0, 7.0, 8.0, 10.0, 12.0, 15.0, 20.0];
const ANGLES: [f64; 4] = [0.0, 20.0, 45.0, 70.0];
const SPEEDS: [f64; 2] = [0.15, 0.30];

fn cases() -> Vec<Case> {
    let mut out = Vec::new();
    let mut add = |feature, angle, speed, rest, roller, trace| out.push(Case { feature, angle, speed, rest, roller, wide: Wide::No, trace });
    // The sweep, with a run-up.
    for &a in &ANGLES {
        for &v in &SPEEDS {
            for &hmm in &HEIGHTS {
                let h = hmm / 1e3;
                let tr = a == 0.0 && v == 0.30 && [5.0, 7.0, 10.0, 20.0].contains(&hmm);
                let tr = tr || (a == 0.0 && v == 0.15 && hmm == 10.0) || (a == 0.0 && v == 0.30 && hmm == 12.0) || (a == 45.0 && v == 0.15 && hmm == 6.0) || (a == 70.0 && v == 0.15 && hmm == 6.0);
                add(Feat::Up(h), a, v, false, 1.0, tr);
                add(Feat::Down(h), a, v, false, 1.0, false);
                add(Feat::Rug(h), a, v, false, 1.0, a == 0.0 && v == 0.30 && hmm == 7.0);
            }
            for w in [1.5, 3.0, 5.0] {
                let tr = (a == 0.0 && v == 0.30 && w == 1.5) || (a == 70.0 && v == 0.15 && w == 5.0);
                add(Feat::Groove(w / 1e3), a, v, false, 1.0, tr);
            }
            add(Feat::Closed, a, v, false, 1.0, a == 0.0 && v == 0.30);
            add(Feat::Slab, a, v, false, 1.0, false);
        }
    }
    // From rest, the castor 2 cm before the feature.
    for &a in &ANGLES {
        for &v in &SPEEDS {
            for &h in &HEIGHTS {
                add(Feat::Up(h / 1e3), a, v, true, 1.0, a == 0.0 && v == 0.30 && h == 10.0);
            }
            for w in [1.5, 3.0, 5.0] {
                add(Feat::Groove(w / 1e3), a, v, true, 1.0, false);
            }
            add(Feat::Closed, a, v, true, 1.0, false);
        }
    }
    // The feature as the trim layer, the step up only.
    for &a in &[0.0, 45.0] {
        for &h in &[5.0, 7.0, 10.0, 12.0, 15.0, 20.0] {
            add(Feat::TrimUp(h / 1e3), a, 0.30, false, 1.0, false);
        }
    }
    // Grooves at the shallow angles, where the roller runs nearly along them.
    for &a in &[60.0, 80.0, 85.0] {
        for &v in &SPEEDS {
            for w in [1.5, 3.0, 5.0] {
                add(Feat::Groove(w / 1e3), a, v, false, 1.0, a == 85.0 && v == 0.15 && w == 1.5);
            }
            add(Feat::Closed, a, v, false, 1.0, a == 85.0 && v == 0.15);
            add(Feat::Slab, a, v, false, 1.0, false);
        }
    }
    // Sensitivity: the castor roller's radius scaled, test only.
    for factor in [1.5, 2.0] {
        for &a in &ANGLES {
            for &v in &SPEEDS {
                for &h in &HEIGHTS {
                    add(Feat::Up(h / 1e3), a, v, false, factor, a == 0.0 && v == 0.30 && h == 20.0 && factor == 2.0);
                    add(Feat::Up(h / 1e3), a, v, true, factor, false);
                }
            }
        }
    }
    // Sensitivity: the roller as one rigid cylinder of the model's full
    // 10 mm width, test only.
    for &a in &[0.0, 45.0, 70.0, 80.0, 85.0] {
        for &v in &SPEEDS {
            for w in [1.5, 3.0, 5.0] {
                out.push(Case { feature: Feat::Groove(w / 1e3), angle: a, speed: v, rest: false, roller: 1.0, wide: Wide::Roller, trace: false });
            }
            out.push(Case { feature: Feat::Closed, angle: a, speed: v, rest: false, roller: 1.0, wide: Wide::Roller, trace: false });
        }
    }
    for &a in &[0.0, 45.0, 70.0] {
        for &v in &SPEEDS {
            for &h in &HEIGHTS {
                out.push(Case { feature: Feat::Up(h / 1e3), angle: a, speed: v, rest: false, roller: 1.0, wide: Wide::Roller, trace: false });
            }
        }
    }
    // Grooves from rest at the shallow angles too.
    for &a in &[60.0, 80.0, 85.0] {
        for &v in &SPEEDS {
            for w in [1.5, 3.0, 5.0] {
                out.push(Case { feature: Feat::Groove(w / 1e3), angle: a, speed: v, rest: true, roller: 1.0, wide: Wide::No, trace: false });
            }
            out.push(Case { feature: Feat::Closed, angle: a, speed: v, rest: true, roller: 1.0, wide: Wide::No, trace: false });
        }
    }
    // Sensitivity: the drive tyres, and the tyres and the roller, as rigid
    // cylinders of the model's full width, test only: what the treads and
    // shoulders cost on a riser.
    for wide in [Wide::Tyres, Wide::All] {
        for &a in &ANGLES {
            for &v in &SPEEDS {
                for &h in &HEIGHTS {
                    out.push(Case { feature: Feat::Up(h / 1e3), angle: a, speed: v, rest: false, roller: 1.0, wide, trace: false });
                }
            }
        }
    }
    out
}

const HEADER: &str = "label,feature,size_mm,angle_deg,speed,start,roller_factor,passed,axle_u_max_mm,axle_u_end_mm,t_pass_s,t_end_s,stop,nose_up_max_deg,nose_down_max_deg,slip_ratio_max,slip_share,v_final,rim_final,yaw_change_deg,swivel_max_deg,v_at_contact,floor_nz_min,castor_t,castor_peak_N,castor_side_N,wheel_l_t,wheel_l_peak_N,wheel_l_side_N,wheel_r_t,wheel_r_peak_N,wheel_r_side_N,bumper_t,bumper_peak_N,bumper_side_N,chassis_t,chassis_peak_N,chassis_side_N,order";

#[test]
#[ignore = "runs about 1040 cases and writes the files named by SWEEPERSIM_STEP_PROBE"]
fn step_probe() {
    let dir = std::path::PathBuf::from(std::env::var_os("SWEEPERSIM_STEP_PROBE").expect("SWEEPERSIM_STEP_PROBE"));
    std::fs::create_dir_all(dir.join("traces")).unwrap();
    let threads: usize = std::env::var("SWEEPERSIM_STEP_THREADS").ok().and_then(|s| s.parse().ok()).unwrap_or(3);
    // `SWEEPERSIM_STEP_ONLY`: run only the cases whose label contains one of
    // these comma-separated parts.
    let only: Option<Vec<String>> =
        std::env::var("SWEEPERSIM_STEP_ONLY").ok().map(|s| s.split(',').map(String::from).collect());
    let cases: Vec<Case> = cases()
        .into_iter()
        .filter(|c| only.as_ref().is_none_or(|parts| parts.iter().any(|p| label(c).contains(p.as_str()))))
        .collect();
    let models: Vec<(f64, Wide, Option<robot::Model>)> =
        [(1.0, Wide::No), (1.5, Wide::No), (2.0, Wide::No), (1.0, Wide::Roller), (1.0, Wide::Tyres), (1.0, Wide::All)]
            .iter()
            .map(|&(f, w)| (f, w, with_roller(f, w)))
            .collect();
    let next = std::sync::atomic::AtomicUsize::new(0);
    let results: Vec<std::sync::Mutex<Option<Done>>> = cases.iter().map(|_| std::sync::Mutex::new(None)).collect();
    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                let Some(case) = cases.get(i) else { break };
                let model = models
                    .iter()
                    .find(|m| m.0 == case.roller && m.1 == case.wide)
                    .and_then(|m| m.2.as_ref())
                    .unwrap_or(&robot::active().model);
                *results[i].lock().unwrap() = Some(simulate(case, model));
            });
        }
    });
    let mut csv = format!("{HEADER}\n");
    let mut ends = String::from("label,group,up_N,side_N,normal_u,normal_z,point_u_mm,point_z_mm\n");
    for (case, result) in cases.iter().zip(&results) {
        let done = result.lock().unwrap().take().unwrap();
        csv.push_str(&done.row);
        csv.push('\n');
        for e in &done.ends {
            ends.push_str(e);
            ends.push('\n');
        }
        if let Some(trace) = &done.trace {
            std::fs::write(dir.join("traces").join(format!("{}.csv", done.key)), trace).unwrap();
        }
        if case.roller == 1.0 && case.wide == Wide::No && !case.rest && case.speed == 0.30 && case.angle == 0.0 {
            println!("{} passed {} axle u max {:.1} mm", done.key, done.passed, done.u_max * 1e3);
        }
    }
    std::fs::write(dir.join("step-probe.csv"), csv).unwrap();
    std::fs::write(dir.join("contacts-end.csv"), ends).unwrap();
}

#[path = "rug_probe.rs"]
mod rug;
