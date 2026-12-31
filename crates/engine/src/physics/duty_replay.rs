// SPDX-License-Identifier: Apache-2.0
//! Replay of a duty trace (what a body was given at each span) into the physics alone: no MCU
//! firmware, no AP. The statement it checks is that the physics' outputs
//! are a function of the per-span duty and supply, the scene and the robot
//! model, and of nothing else (not thread timing, request order or the
//! coupling of the AP): the pose after every span must equal the trace's
//! to the precision it prints (1 um, 10 nrad).
//!
//! A trace leaves out the spans with duty 0 0, no change inside and a pose
//! equal to the last printed one; they are replayed as zero-duty spans from
//! the gaps between ticks, and must leave the pose where it was.
use crate::{
    physics,
    scene::command::SceneSpec,
    world::{Outputs, World},
};
use std::fmt::Write as _;
use sweepersim_error::Error;

/// The pose as a trace prints it: x and y to the micrometre, yaw to
/// 10 nrad. The settling of a robot at rest moves the last digits of the
/// double around.
pub(crate) fn pose_text(pose: [f64; 3]) -> String {
    let fixed = |v: f64, scale: f64| (v * scale).round() as i64 as f64 / scale;
    format!(
        "{:.6} {:.6} {:.8}",
        fixed(pose[0], 1e6),
        fixed(pose[1], 1e6),
        fixed(pose[2], 1e8)
    )
}

/// What a replay found.
#[derive(Debug, Default, PartialEq)]
pub(crate) struct Report {
    /// Spans replayed, of which the trace had left out `elided`.
    pub spans: u64,
    pub elided: u64,
    /// The pose after every span, unrounded.
    pub poses: Vec<[f64; 3]>,
    /// Largest difference from the printed pose: x and y in m, yaw in rad,
    /// and spans whose pose text differs from the trace's.
    pub max_deviation: [f64; 3],
    pub mismatches: u64,
    /// The first of them: span start tick, what the trace says, what the
    /// replay got.
    pub first: Option<(u64, String, String)>,
    // Regression fingerprint over every printed pose, including elided spans.
    #[cfg(test)]
    pub printed_poses: u64,
}

/// One span the trace printed.
struct Line {
    start: u64,
    duty: [f64; 2],
    supply_v: Option<f64>,
    pose: [f64; 3],
    text: String,
}

fn lines(trace: &str) -> Result<(u64, Vec<Line>), Error> {
    let mut first = None;
    let mut out = Vec::new();
    for line in trace.lines() {
        if let Some(tick) = line.strip_prefix("DUTY_FIRST tick=") {
            first = Some(
                tick.trim()
                    .parse()
                    .map_err(|_| Error::fault(format!("bad line {line:?}")))?,
            );
        }
        let Some(fields) = line.strip_prefix("S ") else {
            continue;
        };
        let words: Vec<&str> = fields.split_ascii_whitespace().collect();
        let num = |i: usize| -> Result<f64, Error> {
            words
                .get(i)
                .and_then(|w| w.parse().ok())
                .ok_or_else(|| Error::fault(format!("bad line {line:?}")))
        };
        out.push(Line {
            start: words
                .first()
                .and_then(|w| w.parse().ok())
                .ok_or_else(|| Error::fault(format!("bad line {line:?}")))?,
            duty: [num(1)?, num(2)?],
            // A line without a supply drives the wheels by the duty alone.
            supply_v: if words.len() > 9 { Some(num(9)?) } else { None },
            pose: [num(3)?, num(4)?, num(5)?],
            text: words[3..6].join(" "),
        });
    }
    let first = first.ok_or_else(|| Error::fault("no DUTY_FIRST line: not a duty trace"))?;
    Ok((first, out))
}

/// The replay drives the physics with the trace's duties, not with any
/// electronics.
struct Unpowered;

impl Outputs for Unpowered {
    fn wheels(&self) -> [f64; 2] {
        [0.; 2]
    }
    fn wheels_powered(&self) -> bool {
        false
    }
    fn cleaning(&self) -> [f64; 3] {
        [0.; 3]
    }
    fn fan_powered(&self) -> bool {
        false
    }
    fn charger(&self) -> (crate::sensors::battery::ChargeLimits, bool) {
        Default::default()
    }
}

/// Replay `trace` on a fresh physics worker with the scene `scene` (the
/// `lidar W H CELL X Y YAW GRID [X1 Y1 X2 Y2]` line the run used), if any.
pub(crate) fn replay(
    trace: &str,
    scene: Option<&str>,
    robot: std::sync::Arc<crate::description::Robot>,
) -> Result<Report, Error> {
    let (first, printed) = lines(trace)?;
    let mut world = World::new(robot);
    world.start(0, &Unpowered);
    if let Some(line) = scene {
        let spec = SceneSpec::parse(line)?;
        let room = world.survey(0, &spec.room())?;
        world.enter(0, room, &Unpowered);
    }
    let phy = world.physics.as_ref().expect("a moving body");
    let mut report = Report::default();
    let mut text = pose_text([0.0; 3]);
    let mut at = first;
    let mut supply_v = None;
    let compare = |report: &mut Report,
                   start: u64,
                   want: &str,
                   want_pose: Option<[f64; 3]>,
                   got: [f64; 3]| {
        let got_text = pose_text(got);
        report.poses.push(got);
        #[cfg(test)]
        {
            let hash = if report.spans == 0 {
                0xcbf2_9ce4_8422_2325
            } else {
                report.printed_poses
            };
            report.printed_poses = got_text.bytes().chain([b'\n']).fold(hash, |h, b| {
                (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3)
            });
        }
        if let Some(pose) = want_pose {
            for i in 0..3 {
                report.max_deviation[i] = report.max_deviation[i].max((got[i] - pose[i]).abs());
            }
        }
        if got_text != want {
            report.mismatches += 1;
            report
                .first
                .get_or_insert((start, want.to_string(), got_text));
        }
    };
    for line in &printed {
        if line.start < at || (line.start - first) % physics::SPAN != 0 {
            return Err(Error::fault(format!(
                "span at tick {} is off the grid or out of order",
                line.start
            )));
        }
        while at < line.start {
            let pose = step(phy, at, [0.0; 2], supply_v)?;
            // A left-out span did not move the pose.
            compare(&mut report, at, &text, None, pose);
            report.spans += 1;
            report.elided += 1;
            at += physics::SPAN;
        }
        supply_v = line.supply_v;
        let pose = step(phy, at, line.duty, supply_v)?;
        compare(&mut report, at, &line.text, Some(line.pose), pose);
        text = line.text.clone();
        report.spans += 1;
        at += physics::SPAN;
    }
    Ok(report)
}

fn step(
    phy: &physics::PhysicsHandle,
    now: u64,
    duty: [f64; 2],
    supply_v: Option<f64>,
) -> Result<[f64; 3], Error> {
    match phy.send(physics::Request::Step {
        now,
        duty,
        brushes: [false; 2],
        fan: false,
        supply_v,
    }) {
        physics::Reply::Step(_) => {}
        _ => return Err(Error::fault("the physics thread did not answer Step")),
    }
    match phy.send(physics::Request::Pose) {
        physics::Reply::Pose(pose) => Ok(pose),
        _ => Err(Error::fault("the physics thread did not answer Pose")),
    }
}

/// Replay `trace` with the S50 on an empty floor: a line for each pose and one
/// for the totals, and whether every pose matched the trace.
pub fn replay_s50(trace: &str) -> Result<(String, bool), Error> {
    let robot = crate::description::resolve_value(crate::description::default_id())?.robot;
    let report = replay(trace, None, std::sync::Arc::new(robot))?;
    let mut lines = String::new();
    for pose in &report.poses {
        writeln!(lines, "POSE {pose:?}").unwrap();
    }
    writeln!(
        lines,
        "REPLAY spans={} elided={} mismatches={} max_dev_x_um={:.4} max_dev_y_um={:.4} max_dev_yaw_nrad={:.4}",
        report.spans,
        report.elided,
        report.mismatches,
        report.max_deviation[0] * 1e6,
        report.max_deviation[1] * 1e6,
        report.max_deviation[2] * 1e9
    )
    .unwrap();
    if let Some((tick, want, got)) = &report.first {
        writeln!(
            lines,
            "REPLAY first mismatch at tick {tick}: trace {want} | replay {got}"
        )
        .unwrap();
    }
    Ok((lines, report.mismatches == 0))
}
