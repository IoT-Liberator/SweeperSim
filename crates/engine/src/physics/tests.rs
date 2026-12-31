// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::f64::consts::{FRAC_PI_2, PI};

const DEG: f64 = PI / 180.0;

/// A walled room of `w` × `h` cells of 5 cm.
fn room(w: usize, h: usize) -> String {
    (0..h)
        .flat_map(|j| (0..w).map(move |i| (i, j)))
        .map(|(i, j)| {
            if i == 0 || j == 0 || i == w - 1 || j == h - 1 {
                '#'
            } else {
                '.'
            }
        })
        .collect()
}

/// A worker in a 4 m square room, the robot at `at` in map coordinates.
fn in_room(at: [f64; 3]) -> Worker {
    let mut w = Worker::new();
    let scan = lidar::Lidar::new(80, 80, 0.05, &room(80, 80), at, 0, [0.0; 3])
        .unwrap()
        .with_sensor(description::s50().scanner());
    w.handle(Request::LoadLidar(Box::new(scan)));
    w
}

fn steps(w: &mut Worker, now: &mut u64, spans: usize, duty: [f64; 2]) -> Vec<Event> {
    let mut events = Vec::new();
    for _ in 0..spans {
        let span = w.step(*now, duty);
        assert!(
            span.iter().all(|e| e.tick >= *now && e.tick < *now + SPAN),
            "{span:?} outside the span at {now}"
        );
        assert!(span.windows(2).all(|p| p[0].tick <= p[1].tick));
        events.extend(span);
        *now += SPAN;
    }
    events
}

fn channel(events: &[Event], pick: impl Fn(&Signal) -> Option<bool>) -> Vec<(u64, bool)> {
    events
        .iter()
        .filter_map(|e| pick(&e.signal).map(|v| (e.tick, v)))
        .collect()
}

fn sack_room() -> lidar::Lidar {
    lidar::Lidar::new(80, 80, 0.05, &room(80, 80), [2., 1., FRAC_PI_2], 0, [0.; 3]).unwrap()
}

/// Has `w` publish to `readouts`, as a robot's worker or as an MCU alone's.
fn start_viewer(w: &mut Worker, readouts: &std::sync::Arc<Readouts>, bench: bool) {
    w.truth = true_pose::Writer::begin(readouts.truth.clone());
    w.viewer = Some(Viewer::new(readouts.clone(), w.truth.identity().0, bench));
}

// ── IMU rig: the worker driven the way the firmware does ──

struct Rig {
    w: Worker,
    k: u64,
    integ: [f64; 2],
    half_track: f64,
    /// Every IMU sample: raw gyro and accelerometer words, and the
    /// accelerometer and gyro values they come from.
    samples: Vec<ImuSample>,
    speed: Vec<f64>,
    /// Also ask what must not move the sequence: a snapshot, a flush
    /// and a second sample of the same span.
    busy: bool,
}

impl Rig {
    fn new() -> Self {
        let mut w = Worker::with_model(&description::s50_tyres_centred().model);
        // An ideal sensor, which shows the motion itself; the noise's own
        // tests switch it on.
        w.noise = imu_noise(false, false);
        w.late = None;
        let m = &description::s50().model;
        let y = |n: &str| m.joints.iter().find(|j| j.name == n).unwrap().origin[1];
        let half_track = (y("drive_left") - y("drive_right")).abs() / 2.0;
        Self {
            w,
            k: 0,
            integ: [0.0; 2],
            half_track,
            samples: Vec::new(),
            speed: Vec::new(),
            busy: false,
        }
    }

    fn rim(&self) -> [f64; 2] {
        let s = self.w.dynamics.state();
        [0, 1].map(|i| s.wheels[i].speed * self.w.fit.wheel[i])
    }

    /// One span: duty from a PI controller on both rim speeds.
    fn run_pi(&mut self, secs: f64, v: f64, rate: f64) {
        let target = [v - rate * self.half_track, v + rate * self.half_track];
        for _ in 0..(secs / 0.0025).round() as u64 {
            let rim = self.rim();
            let duty = wheel_pi(&mut self.integ, target, rim);
            self.span(duty);
        }
    }

    fn run_duty(&mut self, secs: f64, duty: [f64; 2]) {
        for _ in 0..(secs / 0.0025).round() as u64 {
            self.span(duty);
        }
    }

    fn span(&mut self, duty: [f64; 2]) {
        self.w.step(self.k * SPAN, duty);
        // An IMU sample every fourth span.
        if self.k % 4 == 1 {
            let Reply::Imu(sample) = self.w.handle(Request::Imu) else {
                panic!()
            };
            self.samples.push(sample);
            if self.busy {
                self.w.handle(Request::Snapshot);
                self.w.handle(Request::LidarFlush(self.k * SPAN + 1));
                let again = self.w.handle(Request::Imu);
                let Reply::Imu(again) = again else { panic!() };
                assert_eq!(sample, again, "two samples of one span");
            }
            self.speed.push({
                let r = self.rim();
                (r[0] + r[1]) / 2.0
            });
        }
        self.k += 1;
    }
}

// ── scenes with geometry ────────────────────────────────────────

use crate::scene::floor_relief::Surface;
use crate::scene::geometry_files::Ground;
use crate::scene::mesh::{tests::patch, MeshScene};
use std::sync::Arc;

/// A scan whose ground is a mesh of these layers.
fn with_mesh(
    scan: lidar::Lidar,
    floor: &[[f64; 9]],
    walls: &[[f64; 9]],
    trim: &[[f64; 9]],
) -> lidar::Lidar {
    let layer = |rows: &[[f64; 9]]| (!rows.is_empty()).then(|| patch(rows));
    let mesh = MeshScene::new(patch(floor), layer(walls), layer(trim));
    scan.attach_ground(Some(Arc::new(Ground {
        mesh: Some(Arc::new(mesh)),
        relief: None,
        regions: Vec::new(),
        glass: Vec::new(),
        finishes: Vec::new(),
    })))
    .unwrap()
}

/// The duties of the test rigs' PI controller on both rim speeds.
fn wheel_pi(integ: &mut [f64; 2], target: [f64; 2], rim: [f64; 2]) -> [f64; 2] {
    std::array::from_fn(|i| {
        let error = target[i] - rim[i];
        integ[i] = (integ[i] + 0.03 * error).clamp(-1.0, 1.0);
        (integ[i] + 0.8 * error).clamp(-1.0, 1.0)
    })
}

#[path = "tests/default_scene.rs"]
mod default_scene;
#[path = "tests/mats.rs"]
mod mats;

/// FNV-1a over the bits of every sample.
fn fingerprint(samples: &[ImuSample]) -> u64 {
    let mut hash = 0xCBF2_9CE4_8422_2325u64;
    let mut eat = |bytes: &[u8]| {
        for b in bytes {
            hash = (hash ^ u64::from(*b)).wrapping_mul(0x0000_0100_0000_01B3);
        }
    };
    for s in samples {
        s.raw
            .0
            .iter()
            .chain(&s.raw.1)
            .for_each(|w| eat(&w.to_le_bytes()));
        s.accel
            .iter()
            .chain(&s.gyro)
            .for_each(|v| eat(&v.to_bits().to_le_bytes()));
    }
    hash
}

/// A drive with every phase the IMU sees: rest, acceleration, a
/// straight line, an arc, a reversal and a stop.
fn drive(rig: &mut Rig) {
    rig.run_duty(0.5, [0.0; 2]);
    rig.run_pi(2.0, 0.3, 0.0);
    rig.run_pi(2.0, 0.3, 0.05);
    rig.run_duty(1.0, [-0.6, -0.6]);
    rig.run_duty(1.0, [0.0; 2]);
}

/// The S50's IMU figures with noise and vibration switched on or off, as
/// a copy of the model file with the two flags edited would have them.
fn imu_noise(noise: bool, vibration: bool) -> imu::Noise {
    let mut figures = description::s50()
        .model
        .sensors
        .iter()
        .find_map(|s| s.imu)
        .unwrap();
    figures.noise_enabled = noise;
    figures.vibration.enabled = vibration;
    imu::Noise::new(Some(figures), 0x5EED)
}

/// 3 s: forward into the east wall, a reversal, then a turn.
fn schedule(m: u64) -> [f64; 2] {
    match m {
        0..=39 => [0.0; 2],
        40..=1499 => [0.8, 0.8],
        1500..=2099 => [-0.5, -0.5],
        _ => [0.6, -0.3],
    }
}

/// What one tick leaves behind, as text that is equal when the bits are.
fn tick_state(r: &TickReply) -> String {
    format!("{r:?}")
}

mod encoders;
mod inertial;
mod published;
mod replies;
mod scanner;
mod soft_bodies;
mod station;
mod switches_and_drops;
mod terrain;
