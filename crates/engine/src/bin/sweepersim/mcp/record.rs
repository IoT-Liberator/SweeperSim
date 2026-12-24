//! What the server keeps of one run, built from the chunks the worker sends,
//! and the evaluation computed from it. Everything here is a function of
//! virtual-time data, so equal runs give equal numbers.

use super::align::{self, Walls};
use super::library::Scene;
use serde_json::{json, Value};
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
/// Body radius used for coverage unless the caller gives another: the S50's
/// circular shell, a nominal figure. It counts the floor under the body, not
/// the narrower brush.
pub const BODY_RADIUS: f64 = 0.175;
/// Where the axle middle of a seated S50 is, ahead of the station's origin:
/// the geometry of the model dock, not measured on a station.
pub const SEATED_M: f64 = 0.232;

/// The firmware's own map, in its odometry frame.
#[derive(Clone)]
pub struct Map2 {
    pub t_ms: f64,
    pub width: usize,
    pub height: usize,
    pub cell: f64,
    pub origin: [f64; 2],
    pub cells: Vec<u8>,
}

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
    pub map: Option<Map2>,
    pub phases: Vec<(f64, String)>,
    pub t_ns: u64,
    pub crash: Option<Value>,
    pub artifacts: Value,
    pub observation: Value,
    /// Body radius of the robot, for coverage and pictures.
    pub radius: f64,
}

impl Record {
    pub fn new(scene: Arc<Scene>, start: [f64; 3], artifacts: Value) -> Self {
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
            radius: BODY_RADIUS,
        }
    }

    pub fn chunk(&mut self, chunk: &mut Value, scrub: &dyn Fn(&str) -> String) {
        self.t_ns = chunk["t"].as_u64().unwrap_or(self.t_ns);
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
                        self.map = Some(Map2 { t_ms, width: w, height: h, cell, origin: [x, y], cells: cells.to_vec() });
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

    /// A point of the firmware's odometry frame in scene coordinates.
    pub fn to_world(&self, x: f64, y: f64) -> [f64; 2] {
        let [sx, sy, yaw] = self.start;
        let (s, c) = yaw.sin_cos();
        [sx + c * x - s * y, sy + s * x + c * y]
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

    /// Cells within `radius` of the path, and when each was first reached.
    pub fn swept(&self, radius: f64) -> Vec<Option<f64>> {
        let scene = &self.scene;
        let mut first = vec![None; scene.width * scene.height];
        let r = (radius / scene.cell).ceil() as i64;
        let mut last = [f64::MAX; 2];
        for (t, x, y) in self.path() {
            if (x - last[0]).hypot(y - last[1]) < scene.cell / 2.0 {
                continue;
            }
            last = [x, y];
            let (cx, cy) = ((x / scene.cell) as i64, (y / scene.cell) as i64);
            for j in (cy - r).max(0)..=(cy + r).min(scene.height as i64 - 1) {
                for i in (cx - r).max(0)..=(cx + r).min(scene.width as i64 - 1) {
                    let dx = (i as f64 + 0.5) * scene.cell - x;
                    let dy = (j as f64 + 0.5) * scene.cell - y;
                    if dx * dx + dy * dy <= radius * radius {
                        first[j as usize * scene.width + i as usize].get_or_insert(t);
                    }
                }
            }
        }
        first
    }

    fn pose_error(&self) -> Value {
        if self.poses.is_empty() {
            return Value::Null;
        }
        let (mut sum, mut max, mut last, mut yaw) = (0.0, 0.0f64, 0.0, 0.0);
        for (t, p) in &self.poses {
            let truth = self.truth_at(*t);
            let at = self.to_world(p[0], p[1]);
            last = (at[0] - truth[0]).hypot(at[1] - truth[1]);
            yaw = wrap(self.start[2] + p[2] - truth[2]).abs();
            sum += last * last;
            max = max.max(last);
        }
        json!({"reports":self.poses.len(),"final_m":round(last),"rms_m":round((sum / self.poses.len() as f64).sqrt()),
            "max_m":round(max),"final_yaw_rad":round(yaw)})
    }

    fn map_error(&self) -> Value {
        let Some(map) = &self.map else { return Value::Null };
        let scene = &self.scene;
        // A truth wall within one truth cell (or one map cell) of a point.
        let reach = scene.cell.max(map.cell);
        let near_wall = |p: [f64; 2]| {
            [-1.0, 0.0, 1.0].iter().any(|dx| [-1.0, 0.0, 1.0].iter().any(|dy| scene.at(p[0] + dx * reach, p[1] + dy * reach) == b'#'))
        };
        let (mut occupied, mut occupied_right, mut free, mut free_right, mut known) = (0u64, 0u64, 0u64, 0u64, 0u64);
        let mut marked = vec![false; scene.width * scene.height];
        let mut points = Vec::new();
        let spread = (reach / scene.cell).round() as i64;
        for j in 0..map.height {
            for i in 0..map.width {
                let c = map.cells[j * map.width + i];
                if c != b'#' && c != b'.' {
                    continue;
                }
                known += 1;
                let p = self.to_world(map.origin[0] + (i as f64 + 0.5) * map.cell, map.origin[1] + (j as f64 + 0.5) * map.cell);
                if c == b'#' {
                    points.push(p);
                    occupied += 1;
                    occupied_right += u64::from(near_wall(p));
                    let (cx, cy) = ((p[0] / scene.cell).floor() as i64, (p[1] / scene.cell).floor() as i64);
                    for y in cy - spread..=cy + spread {
                        for x in cx - spread..=cx + spread {
                            if x >= 0 && y >= 0 && (x as usize) < scene.width && (y as usize) < scene.height {
                                marked[y as usize * scene.width + x as usize] = true;
                            }
                        }
                    }
                } else {
                    free += 1;
                    free_right += u64::from(Scene::open(scene.at(p[0], p[1])));
                }
            }
        }
        // Walls a robot could see: wall cells that border reachable floor.
        let reachable = scene.reachable(self.radius);
        let w = scene.width;
        let (mut walls, mut found) = (0u64, 0u64);
        for (index, cell) in scene.grid.iter().enumerate() {
            let (x, y) = (index % w, index / w);
            let borders = *cell == b'#'
                && [(x.wrapping_sub(1), y), (x + 1, y), (x, y.wrapping_sub(1)), (x, y + 1)]
                    .iter()
                    .any(|&(i, j)| i < w && j < scene.height && reachable[j * w + i]);
            if borders {
                walls += 1;
                found += u64::from(marked[index]);
            }
        }
        let ratio = |a: u64, b: u64| (b > 0).then(|| round(a as f64 / b as f64));
        let mut out = json!({"at_ms":map.t_ms,"known_cells":known,"occupied_precision":ratio(occupied_right, occupied),
            "free_accuracy":ratio(free_right, free),"wall_recall":ratio(found, walls),"tolerance_m":round(reach)});
        let faces = Walls::new(scene);
        if points.len() < align::LEAST || faces.is_empty() {
            out["wall_error_rms_m"] = Value::Null;
            out["wall_error_p95_m"] = Value::Null;
            out["aligned"] = Value::Null;
            return out;
        }
        let pivot = [self.start[0], self.start[1]];
        let (rms, p95) = faces.error(&points);
        let mut offset = faces.align(&points, pivot);
        let mut fitted = faces.error(&align::apply(&points, pivot, offset));
        // A fit that does not help is not reported.
        if fitted.0 > rms {
            (offset, fitted) = ([0.0; 3], (rms, p95));
        }
        out["wall_error_rms_m"] = json!(round(rms));
        out["wall_error_p95_m"] = json!(round(p95));
        out["aligned"] = json!({"wall_error_rms_m":round(fitted.0),"wall_error_p95_m":round(fitted.1),
            "offset":{"dx_m":round(offset[0]),"dy_m":round(offset[1]),"yaw_rad":round(offset[2])}});
        out
    }

    /// A true pose against the pose of a seated S50: [`SEATED_M`] in front
    /// of the station, facing back at it. Both errors are 0 when docked.
    pub fn dock_error(&self, pose: [f64; 3]) -> Option<Value> {
        self.scene.dock.map(|[x, y, yaw]| {
            let (sx, sy) = (x + SEATED_M * yaw.cos(), y + SEATED_M * yaw.sin());
            json!({"distance_m":round((pose[0] - sx).hypot(pose[1] - sy)),
                "heading_error_rad":round(wrap(pose[2] - yaw - std::f64::consts::PI).abs()),
                "from_station_origin_m":round((pose[0] - x).hypot(pose[1] - y)),
                "from_station_outward_heading_rad":round(wrap(pose[2] - yaw).abs()),
                "note":"distance_m and heading_error_rad are against the seated pose of the S50 model, 0 when perfectly docked; battery.docked says whether the charge contacts close"})
        })
    }

    /// The evaluation of the run. `radius` is the swept radius for coverage.
    pub fn evaluate(&self, radius: f64) -> Value {
        let scene = &self.scene;
        let duration = self.t_ns as f64 / 1e9;
        let reachable = scene.reachable(radius);
        let swept = self.swept(radius);
        let total = reachable.iter().filter(|r| **r).count();
        let covered = reachable.iter().zip(&swept).filter(|(r, s)| **r && s.is_some()).count();
        let area = scene.cell * scene.cell;
        let (mut distance, mut stationary, mut effort, mut top_speed) = (0.0, 0.0, 0.0, 0.0f64);
        let mut previous = (0.0, self.start[0], self.start[1]);
        for s in &self.samples {
            let step = (s[1] - previous.1).hypot(s[2] - previous.2);
            let dt = (s[0] - previous.0) / 1e3;
            distance += step;
            if dt > 0.0 {
                top_speed = top_speed.max(step / dt);
                if step / dt < 0.005 {
                    stationary += dt;
                }
                if s.len() > 5 {
                    effort += (s[4].abs() + s[5].abs()) * dt;
                }
            }
            previous = (s[0], s[1], s[2]);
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
        let mut energy = json!({"modeled": battery.is_some(), "duty_seconds": round(effort), "note": "sum of |duty| over time"});
        if battery.is_none() {
            energy["note"] = json!("no battery in this session (the description has no charging side); sum of |duty| over time");
        }
        let mut metrics = json!({
            "duration_s": round(duration),
            "crashed": self.crash.is_some(),
            "distance_m": round(distance),
            "max_speed_m_s": round(top_speed),
            "stationary_s": round(stationary),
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

pub fn wrap(angle: f64) -> f64 {
    let turn = std::f64::consts::TAU;
    (angle + turn / 2.0).rem_euclid(turn) - turn / 2.0
}

/// Four decimals: enough for metres and radians, and short on the wire.
pub fn round(v: f64) -> f64 {
    (v * 1e4).round() / 1e4
}
