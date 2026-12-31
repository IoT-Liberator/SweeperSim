// SPDX-License-Identifier: Apache-2.0
use super::*;

#[path = "tests/box_edges.rs"]
mod box_edges;
#[path = "tests/k10_plus.rs"]
mod k10_plus;
#[path = "tests/turns.rs"]
mod turns;

const S50: &str = include_str!("../../../../../robots/s50/robot.sdf");

fn s50() -> Model {
    Model::parse(S50).unwrap()
}

fn run(d: &mut Dynamics, seconds: f64, duty: [f64; 2]) {
    for _ in 0..(seconds * RATE).round() as usize {
        d.step(duty);
    }
}

const DEG: f64 = std::f64::consts::PI / 180.0;
const WHEEL: f64 = 0.035;
const TRACK: f64 = 0.239;
/// Between the places the tyres bear on (`sim:bearing_offset`): what the
/// robot turns about.
const BEARING: f64 = TRACK + 2.0 * 0.002;
/// Planar prediction of a wheel's rim speed at a duty: the motor's
/// torque line less the gear friction, 0.5 m/s free speed, 0.65 N·m
/// stall and 0.10 N·m friction.
fn rim_speed(duty: f64) -> f64 {
    0.5 * (duty.abs() - 0.10 / 0.65).max(0.0) * duty.signum()
}

fn forward(s: &State) -> f64 {
    let (sin, cos) = s.attitude[2].sin_cos();
    s.velocity[0] * cos + s.velocity[1] * sin
}

fn speed(s: &State) -> f64 {
    s.velocity[0].hypot(s.velocity[1])
}

/// A robot that has settled on the default floor.
fn settled(friction: f64) -> Dynamics {
    let mut d = Dynamics::new(&s50(), friction);
    run(&mut d, 1.0, [0.0; 2]);
    d
}

#[test]
fn rest() {
    let mut d = Dynamics::new(&s50(), 0.70);
    run(&mut d, 2.0, [0.0; 2]);
    let s = *d.state();
    let weight = 3.5 * GRAVITY;
    let loads = s.wheels[0].load + s.wheels[1].load + s.caster_load;
    println!(
        "loads {:.3} + {:.3} + castor {:.3} = {loads:.3} N of {weight:.3} N; suspension {:.3?} mm; \
         roll {:.3}° pitch {:.3}°; speed {:.2e} m/s",
        s.wheels[0].load,
        s.wheels[1].load,
        s.caster_load,
        s.suspension.map(|q| q * 1e3),
        s.attitude[0] / DEG,
        s.attitude[1] / DEG,
        speed(&s),
    );
    assert!((loads - weight).abs() < 0.01 * weight, "{loads} N");
    assert!(
        s.suspension.iter().all(|q| q.abs() < 0.0015),
        "{:?}",
        s.suspension
    );
    assert!(
        s.attitude[0].abs() < 0.5 * DEG && s.attitude[1].abs() < 0.5 * DEG,
        "{:?}",
        s.attitude
    );
    assert!(
        speed(&s) < 1e-4 && s.velocity[2].abs() < 1e-4,
        "{:?}",
        s.velocity
    );
    // Sitting still over two more seconds: no creep, no jitter, no
    // turn and no encoder motion.
    let still = held_still(&mut d, &s50(), 0.0, 2.0);
    let creep = still.moved / 2.0;
    println!(
        "creep {creep:.3e} m/s, jitter {:.2e} m/s, turned {:.1e} rad at up to {:.1e} rad/s, wheels {:.1e} {:.1e} rad",
        still.jitter, still.turned, still.spin, still.wheels[0], still.wheels[1]
    );
    assert!(
        creep < 1e-6 && still.jitter < 1e-4,
        "creep {creep:e} m/s, jitter {:e} m/s",
        still.jitter
    );
    assert!(
        still.turned < 1e-6 && still.spin < 1e-4,
        "{} {}",
        still.turned,
        still.spin
    );
    assert!(still.wheels.iter().all(|a| *a < 1e-5), "{:?}", still.wheels);
}

fn block(center: [f64; 3], half: [f64; 3], friction: f64) -> Block {
    Block {
        center,
        half,
        yaw: 0.0,
        friction,
    }
}

/// A wall whose face is at x = 0.5 m.
fn wall(d: &mut Dynamics) {
    d.add_box(block([0.55, 0.0, 0.1], [0.05, 1.0, 0.1], 0.5));
}

/// Kinetic energy of the whole robot, J.
fn kinetic(d: &Dynamics, model: &Model) -> f64 {
    model
        .links
        .iter()
        .enumerate()
        .map(|(i, link)| {
            let (v, w) = d.velocities[i];
            let local = d.bodies[d.links[i]].rotation().inverse() * w;
            let [a, b, c] = link.inertia;
            0.5 * link.mass * v.length_squared()
                + 0.5 * (a * local.x.powi(2) + b * local.y.powi(2) + c * local.z.powi(2))
        })
        .sum()
}

/// What moved over `seconds` at zero duty after `settle` seconds of it.
struct Stillness {
    /// Largest change of each wheel's angle, rad.
    wheels: [f64; 2],
    /// Largest chassis angular speed, rad/s.
    spin: f64,
    /// Largest move of the axle, m, and turn of the chassis, rad.
    moved: f64,
    turned: f64,
    /// Largest speed of the axle, m/s.
    jitter: f64,
    /// Kinetic energy at the start and its largest value after, J.
    energy: [f64; 2],
}

fn held_still(d: &mut Dynamics, model: &Model, settle: f64, seconds: f64) -> Stillness {
    run(d, settle, [0.0; 2]);
    let start = *d.state();
    let mut still = Stillness {
        wheels: [0.0; 2],
        spin: 0.0,
        moved: 0.0,
        turned: 0.0,
        jitter: 0.0,
        energy: [kinetic(d, model); 2],
    };
    for _ in 0..(seconds * RATE) as usize {
        d.step([0.0; 2]);
        let s = d.state();
        for i in 0..2 {
            still.wheels[i] =
                still.wheels[i].max((s.wheels[i].angle - start.wheels[i].angle).abs());
        }
        still.spin = still.spin.max(Vector::from(s.angular_velocity).length());
        still.moved = still
            .moved
            .max((Vector::from(s.axle) - Vector::from(start.axle)).length());
        still.jitter = still.jitter.max(Vector::from(s.velocity).length());
        let [w, x, y, z] = s.orientation;
        let [w0, x0, y0, z0] = start.orientation;
        let turn = Rotation::from_xyzw(x, y, z, w) * Rotation::from_xyzw(x0, y0, z0, w0).inverse();
        still.turned = still.turned.max(turn.to_scaled_axis().length());
        still.energy[1] = still.energy[1].max(kinetic(d, model));
    }
    still
}

fn schedule(step: usize) -> [f64; 2] {
    match step / 250 {
        0 => [0.0, 0.0],
        1 | 2 => [0.6, 0.6],
        3 => [0.6, -0.3],
        4 => [-0.5, -0.5],
        5 => [1.0, 0.2],
        _ => [0.3, 0.35],
    }
}

/// Pivot, straight run and rest of `held_still`, as the default-floor
/// tests above measure them, on the default floor or on a mesh floor.
struct Flat {
    /// Yaw rate at the end of 3 s at duty ±0.4, rad/s; largest wander
    /// of the axle, m; castor swivel at the end, rad, and its rate over
    /// the last 0.5 s, rad/s.
    pivot: [f64; 4],
    /// 3 s at duty 0.5: speed, m/s; sideways drift per metre; heading
    /// change, rad.
    straight: [f64; 3],
    /// Largest roll, pitch and yaw rate over 2 s at rest, rad/s.
    rest: [f64; 3],
}

fn flat(model: &Model, mesh: Option<&crate::scene::mesh::MeshScene>) -> Flat {
    let fresh = || {
        let mut d = Dynamics::new(model, 0.70);
        if let Some(mesh) = mesh {
            d.install_mesh(mesh, Pose::IDENTITY, 0.5);
        }
        run(&mut d, 1.0, [0.0; 2]);
        d
    };
    let mut d = fresh();
    let start = *d.state();
    let mut wander: f64 = 0.0;
    let mut swivel = Vec::new();
    for _ in 0..1200 {
        d.step([-0.4, 0.4]);
        let s = d.state();
        wander = wander.max((s.axle[0] - start.axle[0]).hypot(s.axle[1] - start.axle[1]));
        swivel.push(s.swivel);
    }
    let s = *d.state();
    let pivot = [
        s.angular_velocity[2],
        wander,
        s.swivel,
        (swivel[1199] - swivel[999]) / (200.0 * DT),
    ];
    let mut d = fresh();
    let start = *d.state();
    run(&mut d, 3.0, [0.5; 2]);
    let s = *d.state();
    let travel = s.axle[0] - start.axle[0];
    let straight = [
        forward(&s),
        (s.axle[1] - start.axle[1]) / travel,
        s.attitude[2] - start.attitude[2],
    ];
    let mut d = fresh();
    run(&mut d, 1.0, [0.0; 2]);
    let mut rest = [0.0_f64; 3];
    for _ in 0..800 {
        d.step([0.0; 2]);
        for (p, w) in rest.iter_mut().zip(d.state().angular_velocity) {
            *p = p.max(w.abs());
        }
    }
    Flat {
        pivot,
        straight,
        rest,
    }
}

mod drive;
mod floor;
mod repeatability;
mod rest;
mod walls;
