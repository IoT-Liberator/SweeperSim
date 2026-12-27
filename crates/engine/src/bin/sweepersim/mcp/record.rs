// SPDX-License-Identifier: Apache-2.0
//! What the server keeps of one run, built from the chunks the worker sends,
//! and the evaluation computed from it. Everything here is a function of
//! virtual-time data, so equal runs give equal numbers.

use super::library::Scene;
use serde_json::{json, Value};
use sweepersim_engine::derived::{map_error, pose_error, Berth, FirmwareMap, Travel};
use sweepersim_engine::host::RobotFacts;
use std::sync::Arc;

/// Columns of a sample row, in the worker's order. Board sessions fill the
/// first four only.
pub const COLUMNS: [&str; 15] = [
    "t_ms", "x", "y", "yaw", "wheel.left.duty", "wheel.right.duty", "wheel.left.speed", "wheel.right.speed",
    "wheel.left.pulses", "wheel.right.pulses",
    "bumper", "cliff", "imu.gyro.z", "imu.accel.x", "imu.accel.y",
];
const MAX_EVENTS: usize = 100_000;
const MAX_LINES: usize = 20_000;
const MAX_LINE_BYTES: usize = 1 << 20;
const MAX_REPORTS: usize = 20_000;
#[derive(Clone)]
pub struct Record {
    pub scene: Arc<Scene>,
    pub start: [f64; 3],
    pub samples: Vec<Vec<f64>>,
    pub events: Vec<Value>,
    pub events_dropped: u64,
    /// (virtual ms at the end of the chunk that printed it, line).
    pub lines: Vec<(f64, String)>,
    pub lines_dropped: u64,
    partial: String,
    /// Latest range per degree of bearing: (angle, range).
    pub scan: Vec<Option<[f64; 2]>>,
    pub poses: Vec<(f64, [f64; 3])>,
    pub map: Option<FirmwareMap>,
    pub phases: Vec<(f64, String)>,
    pub t_ns: u64,
    pub crash: Option<Value>,
    pub artifacts: Value,
    pub observation: Value,
    /// Body radius of the robot, for coverage and pictures.
    pub radius: f64,
    /// Where the robot stands docked: in a scene that marks a station, for a
    /// robot with charging contacts.
    pub berth: Option<Berth>,
    /// Seconds in which a drive wheel has slipped.
    pub slip_s: f64,
}

impl Record {
    pub fn new(scene: Arc<Scene>, robot: &RobotFacts, start: [f64; 3], artifacts: Value) -> Self {
        let station = robot.station.unwrap_or(scene.station());
        let berth = scene.dock.zip(robot.contacts_ahead_m).and_then(|(at, ahead)| Berth::new(station, at, ahead).ok());
        Self {
            scene,
            start,
            samples: Vec::new(),
            events: Vec::new(),
            events_dropped: 0,
            lines: Vec::new(),
            lines_dropped: 0,
            partial: String::new(),
            scan: vec![None; 360],
            poses: Vec::new(),
            map: None,
            phases: Vec::new(),
            t_ns: 0,
            crash: None,
            artifacts,
            observation: Value::Null,
            radius: robot.radius_m,
            berth,
            slip_s: 0.0,
        }
    }

    pub fn chunk(&mut self, chunk: &mut Value, scrub: &dyn Fn(&str) -> String) {
        self.t_ns = chunk["t"].as_u64().unwrap_or(self.t_ns);
        self.slip_s = chunk["slip"].as_f64().unwrap_or(self.slip_s);
        let t_ms = self.t_ns as f64 / 1e6;
        for row in chunk["s"].as_array().into_iter().flatten() {
            let row: Vec<f64> = row.as_array().into_iter().flatten().filter_map(Value::as_f64).collect();
            if row.len() >= 4 {
                // Closing publishes the final instant again.
                match self.samples.last_mut() {
                    Some(last) if last[0] == row[0] => *last = row,
                    _ => self.samples.push(row),
                }
            }
        }
        if let Some(Value::Array(events)) = chunk.get_mut("e").map(Value::take) {
            for mut event in events {
                if self.events.len() >= MAX_EVENTS {
                    self.events_dropped += 1;
                    continue;
                }
                if let Some(Value::String(text)) = event.get("text") {
                    event["text"] = json!(scrub(text));
                }
                event["seq"] = json!(self.events.len() + 1);
                if event["kind"] == "console" {
                    let t = event["t_ns"].as_f64().unwrap_or(0.0) / 1e6;
                    // A line is as long as the console takes: a map is one.
                    let text = event["text"].as_str().unwrap_or("").to_string();
                    self.line(t, text);
                }
                self.events.push(event);
            }
        }
        for ray in chunk["r"].as_array().into_iter().flatten() {
            let (Some(angle), Some(range)) = (ray[0].as_f64(), ray[1].as_f64()) else { continue };
            let degree = angle.to_degrees().round().rem_euclid(360.0) as usize % 360;
            self.scan[degree] = Some([angle, range]);
        }
        if let Some(text) = chunk["l"].as_str() {
            self.console(t_ms, text, scrub);
        }
    }

    pub fn console(&mut self, t_ms: f64, text: &str, scrub: &dyn Fn(&str) -> String) {
        for piece in text.split_inclusive('\n') {
            if self.partial.len() < MAX_LINE_BYTES {
                self.partial.push_str(piece);
            }
            if piece.ends_with('\n') {
                let line = std::mem::take(&mut self.partial);
                self.line(t_ms, scrub(line.trim_end()));
            }
        }
    }

    pub fn finish_console(&mut self, scrub: &dyn Fn(&str) -> String) {
        if !self.partial.is_empty() {
            let line = std::mem::take(&mut self.partial);
            self.line(self.t_ns as f64 / 1e6, scrub(line.trim_end()));
        }
    }

    fn line(&mut self, t_ms: f64, line: String) {
        // A panic that cannot unwind prints a backtrace of the whole server
        // process. Its frames say nothing about the firmware's own logic and
        // name the build machine's files.
        if backtrace_frame(&line) {
            return;
        }
        let line = without_thread_id(line);
        let mut words = line.split_ascii_whitespace();
        match words.next() {
            Some("@pose") => {
                let v: Vec<f64> = words.filter_map(|w| w.parse().ok()).filter(|v: &f64| v.is_finite()).collect();
                if let [x, y, yaw] = v[..] {
                    if self.poses.len() < MAX_REPORTS {
                        self.poses.push((t_ms, [x, y, yaw]));
                    }
                }
            }
            Some("@phase") => {
                if let Some(name) = words.next() {
                    if self.phases.len() < 256 {
                        self.phases.push((t_ms, name.chars().take(40).collect()));
                    }
                }
            }
            Some("@map") => {
                let mut number = || words.next().and_then(|w| w.parse::<f64>().ok()).filter(|v| v.is_finite());
                if let (Some(w), Some(h), Some(cell), Some(x), Some(y)) = (number(), number(), number(), number(), number()) {
                    let cells = words.next().unwrap_or("").as_bytes();
                    let (w, h) = (w as usize, h as usize);
                    if w > 0 && h > 0 && w.checked_mul(h) == Some(cells.len()) && (0.005..=1.0).contains(&cell) {
                        self.map = Some(FirmwareMap { t_ms, width: w, height: h, cell, origin: [x, y], cells: cells.to_vec() });
                    }
                }
            }
            _ => {}
        }
        if self.lines.len() >= MAX_LINES {
            self.lines.remove(0);
            self.lines_dropped += 1;
        }
        self.lines.push((t_ms, line));
    }

    /// The true pose at or just before a time.
    fn truth_at(&self, t_ms: f64) -> [f64; 3] {
        let i = self.samples.partition_point(|s| s[0] <= t_ms + 1e-9);
        match i.checked_sub(1) {
            Some(i) => [self.samples[i][1], self.samples[i][2], self.samples[i][3]],
            None => self.start,
        }
    }

    /// Positions the robot has been at, starting pose first.
    pub fn path(&self) -> impl Iterator<Item = (f64, f64, f64)> + '_ {
        std::iter::once((0.0, self.start[0], self.start[1])).chain(self.samples.iter().map(|s| (s[0], s[1], s[2])))
    }

    /// Cells of the floor within `radius` of the path, and when each was
    /// first reached.
    pub fn swept(&self, radius: f64) -> Vec<Option<f64>> {
        self.scene.floor().swept(self.path(), radius)
    }

    fn pose_error(&self) -> Value {
        match pose_error(self.start, &self.poses, |t| self.truth_at(t)) {
            None => Value::Null,
            Some(e) => json!({"reports":e.reports,"final_m":round(e.final_m),"rms_m":round(e.rms_m),
                "max_m":round(e.max_m),"final_yaw_rad":round(e.final_yaw_rad)}),
        }
    }

    fn map_error(&self) -> Value {
        let Some(map) = &self.map else { return Value::Null };
        let floor = self.scene.floor();
        let e = map_error(&floor, &floor.reachable(self.scene.start, self.radius), map, self.start);
        let mut out = json!({"at_ms":map.t_ms,"known_cells":e.known_cells,"occupied_precision":e.occupied_precision.map(round),
            "free_accuracy":e.free_accuracy.map(round),"wall_recall":e.wall_recall.map(round),"tolerance_m":round(e.tolerance_m)});
        let Some((walls, fit)) = e.walls else {
            out["wall_error_rms_m"] = Value::Null;
            out["wall_error_p95_m"] = Value::Null;
            out["aligned"] = Value::Null;
            return out;
        };
        out["wall_error_rms_m"] = json!(round(walls.rms_m));
        out["wall_error_p95_m"] = json!(round(walls.p95_m));
        out["aligned"] = json!({"wall_error_rms_m":round(fit.walls.rms_m),"wall_error_p95_m":round(fit.walls.p95_m),
            "offset":{"dx_m":round(fit.offset[0]),"dy_m":round(fit.offset[1]),"yaw_rad":round(fit.offset[2])}});
        out
    }

    /// A true pose against the pose of the seated robot; both errors are 0
    /// when docked.
    pub fn dock_error(&self, pose: [f64; 3]) -> Option<Value> {
        self.berth.map(|berth| {
            let e = berth.error(pose);
            json!({"distance_m":round(e.distance_m),
                "heading_error_rad":round(e.heading_error_rad),
                "from_station_origin_m":round(e.from_station_origin_m),
                "from_station_outward_heading_rad":round(e.from_station_outward_heading_rad),
                "note":"distance_m and heading_error_rad are against the seated pose of the robot, 0 when perfectly docked; battery.docked says whether the charge contacts close"})
        })
    }

    /// The evaluation of the run. `radius` is the swept radius for coverage.
    pub fn evaluate(&self, radius: f64) -> Value {
        let scene = &self.scene;
        let duration = self.t_ns as f64 / 1e9;
        let reachable = scene.floor().reachable(scene.start, radius);
        let swept = self.swept(radius);
        let total = reachable.iter().filter(|r| **r).count();
        let covered = reachable.iter().zip(&swept).filter(|(r, s)| **r && s.is_some()).count();
        let area = scene.cell * scene.cell;
        let mut travel = Travel::from(self.start);
        for s in &self.samples {
            travel.to(s[0], s[1], s[2], (s.len() > 5).then(|| [s[4], s[5]]));
        }
        let rising = |kind: &str, which: &str| {
            self.events.iter().filter(|e| e["kind"] == kind && e["active"] == true && (which.is_empty() || e["which"] == which)).count()
        };
        let pose = self.truth_at(f64::MAX);
        let dock = self.dock_error(pose);
        let mut phases = Vec::new();
        for (i, (from, name)) in self.phases.iter().enumerate() {
            let to = self.phases.get(i + 1).map_or(self.t_ns as f64 / 1e6, |p| p.0);
            let mut length = 0.0;
            let mut last: Option<(f64, f64)> = None;
            for s in self.samples.iter().filter(|s| s[0] >= *from && s[0] <= to) {
                if let Some((x, y)) = last {
                    length += (s[1] - x).hypot(s[2] - y);
                }
                last = Some((s[1], s[2]));
            }
            let gained = reachable
                .iter()
                .zip(&swept)
                .filter(|(r, s)| **r && s.is_some_and(|t| t >= *from && t < to))
                .count();
            phases.push(json!({"name":name,"start_s":round(from / 1e3),"duration_s":round((to - from) / 1e3),
                "distance_m":round(length),"new_covered_m2":round(gained as f64 * area)}));
        }
        // Only a session with a board model has a pack to speak of.
        let board = &self.observation["board"];
        let battery = board["battery.soc"].as_f64().map(|soc| {
            let (mut charging, mut since) = (0.0, None);
            for e in self.events.iter().filter(|e| e["kind"] == "board" && e["which"] == "charger.charging") {
                let t = e["t_ns"].as_f64().unwrap_or(0.0) / 1e9;
                match (e["active"] == true, since) {
                    (true, None) => since = Some(t),
                    (false, Some(from)) => {
                        charging += t - from;
                        since = None;
                    }
                    _ => {}
                }
            }
            charging += since.map_or(0.0, |from| duration - from);
            json!({"soc":round(soc),"voltage_v":board["battery.voltage"],"charging_s":round(charging),
                "charging":board["charger.charging"] == 1.0,"docked":board["dock.present"] == 1.0})
        });
        let mut energy = json!({"modeled": battery.is_some(), "duty_seconds": round(travel.duty_seconds), "note": "sum of |duty| over time"});
        if battery.is_none() {
            energy["note"] = json!("no battery in this session (the description has no charging side); sum of |duty| over time");
        }
        let mut metrics = json!({
            "duration_s": round(duration),
            "crashed": self.crash.is_some(),
            "distance_m": round(travel.distance_m),
            "max_speed_m_s": round(travel.top_speed_m_s),
            "stationary_s": round(travel.stationary_s),
            "wheel_slip_s": round(self.slip_s),
            "collisions": {"count": rising("bumper", ""), "left": rising("bumper", "left"), "right": rising("bumper", "right")},
            "cliff_events": rising("cliff", ""),
            "coverage": {"fraction": if total > 0 { round(covered as f64 / total as f64) } else { 0.0 },
                "covered_m2": round(covered as f64 * area), "reachable_m2": round(total as f64 * area), "radius_m": radius,
                "note": "floor under a disc of radius_m, over the floor plan; an estimate of cleaned area"},
            "final_pose": {"x": round(pose[0]), "y": round(pose[1]), "yaw": round(pose[2])},
            "from_start_m": round((pose[0] - self.start[0]).hypot(pose[1] - self.start[1])),
            "dock": dock,
            "odometry": self.pose_error(),
            "map": self.map_error(),
            "phases": phases,
            "energy": energy,
        });
        if let Some(battery) = battery {
            metrics["battery"] = battery;
        }
        metrics
    }
}

fn backtrace_frame(line: &str) -> bool {
    let text = line.trim_start();
    if text.len() == line.len() {
        return false;
    }
    let numbered = text.split_once(':').is_some_and(|(n, rest)| {
        let rest = rest.trim_start();
        !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()) && (rest.starts_with("0x") || rest.contains("::") || rest.starts_with('_'))
    });
    numbered || (text.starts_with("at ") && text.contains(".rs:"))
}

/// `thread 'x' (1234) panicked`: the number is the host's and would make
/// equal runs differ.
fn without_thread_id(line: String) -> String {
    if let Some(rest) = line.strip_prefix("thread '") {
        if let Some((name, after)) = rest.split_once("' (") {
            if let Some((id, after)) = after.split_once(") ") {
                if id.bytes().all(|b| b.is_ascii_digit()) {
                    return format!("thread '{name}' {after}");
                }
            }
        }
    }
    line
}

/// Four decimals: enough for metres and radians, and short on the wire.
pub fn round(v: f64) -> f64 {
    (v * 1e4).round() / 1e4
}
