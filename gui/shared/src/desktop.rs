// SPDX-License-Identifier: Apache-2.0
//! Renderer-neutral desktop commands and derived UI values.
use crate::{channel_name, strings as s, Result, Session, Settings, CHANNEL_COUNT, HZ};
/// How far before the analyzer window a silent channel is still looked up.
const LOOKBACK: usize = 200_000;
use std::io::{Read, Seek, SeekFrom};

pub const STEPS: [u64; 6] = [1, 72, 7200, 72000, 720000, 14400000];
pub struct Lane {
    pub name: String,
    pub linux: bool,
    pub markers: Vec<(f64, u64)>,
    pub channel: usize,
    pub value: Option<u64>,
    /// Spans of the window, as fractions of it, that were not recorded.
    pub gaps: Vec<(f64, f64)>,
}

impl Settings {
    /// Recordings and scheduled commands are per-run options.
    pub fn repeat(&self) -> Self {
        Self {
            record: Default::default(),
            power: false,
            start_at: None,
            ..self.clone()
        }
    }
    pub fn check(&self) -> Result<()> {
        let robot = crate::catalog::robot(self.robot_value())?;
        if self.board() || self.bench() {
            if let Some(why) = robot.libraries_only {
                return Err(why);
            }
        }
        if self.board() {
            self.validate_board()?;
        }
        if !self.scene.is_file() {
            return Err(s::error_no_scene());
        }
        if self.bench() && !self.flash.is_file() {
            return Err(s::error_no_flash());
        }
        let motion = robot.processors.iter().any(|p| p.role == "motion");
        let libraries = if self.whole.as_os_str().is_empty() {
            self.nav.is_file() && (!motion || self.mcu.is_file())
        } else {
            self.whole.is_file()
        };
        if !self.bench() && !self.board() && !libraries {
            return Err(s::error_no_libraries());
        }
        if self.power && (!self.board() || self.record.as_os_str().is_empty()) {
            return Err(s::error_power_needs_record());
        }
        if self.bench() && !self.record.as_os_str().is_empty() {
            return Err(s::error_bench_no_record());
        }
        if self.record.exists() {
            return Err(s::error_new_recording());
        }
        Ok(())
    }
}
impl crate::RunCapture {
    pub(super) fn verify(&self) -> Result<()> {
        if self.path.as_os_str().is_empty() {
            return Err(s::fault_no_recording());
        }
        let mut f = std::fs::File::open(&self.path).map_err(crate::err)?;
        let mut magic = [0; 8];
        let mut footer = [0; 8];
        f.read_exact(&mut magic).map_err(crate::err)?;
        f.seek(SeekFrom::End(-8)).map_err(crate::err)?;
        f.read_exact(&mut footer).map_err(crate::err)?;
        let expected = self.magic();
        if &magic != expected || &footer != b"RSimIDX1" {
            return Err(s::fault_missing_recording_header_or_index());
        }
        Ok(())
    }
}
impl Session {
    /// Check only a finished session, without reading the whole recording into RAM.
    pub fn verify_recording(&mut self, require_compasses: bool) -> Result<()> {
        if self.running() || self.status != Some(0) {
            return Err(s::fault_incomplete_session());
        }
        self.capture.verify()?;
        if require_compasses {
            self.view
                .finish_power(&self.capture.path)
                .map_err(crate::err)?;
        }
        Ok(())
    }
    pub fn electrical(&mut self) -> Result<()> {
        if self.capture.power {
            self.view
                .read_power(&self.capture.path)
                .map_err(crate::err)?;
        }
        Ok(())
    }
    // All bench state transitions live here, independent of the toolkit.
    pub fn drive_confirmed(&self, v: f64, yaw: f64) -> bool {
        let cmd = &self.bench["motion"]["command"];
        cmd[0]
            .as_f64()
            .is_some_and(|x| (x - v / 1000.).abs() < 1e-5)
            && cmd[1].as_f64().is_some_and(|x| (x - yaw).abs() < 1e-5)
    }
    pub fn pause_for_pose(&mut self) {
        if self.config.bench() {
            self.paused = true;
            self.until = None;
        }
    }
    pub fn drive(&mut self, forward_mm_s: f64, yaw_rad_s: f64, brake: bool) {
        if !self.config.bench()
            || !self.running()
            || !forward_mm_s.is_finite()
            || !yaw_rad_s.is_finite()
        {
            return;
        }
        self.until = None;
        if brake {
            self.send("drive 0 0");
        } else {
            self.paused = false;
            let v = forward_mm_s.clamp(-300., 300.) / 1000.;
            let w = yaw_rad_s.clamp(-1.5, 1.5);
            self.send(&format!("drive {v} {w}"));
        }
    }
    pub fn until_next(&mut self, version: bool) {
        if !self.config.bench() {
            return;
        }
        let key = if version { "replies" } else { "dataBytes" };
        self.until = Some((key, self.bench[key].as_u64().unwrap_or(0)));
        if version && self.bench["version"] == true {
            self.send("version");
        }
        self.paused = false;
    }
    pub fn console(&self, linux: bool) -> String {
        let lines = if linux { &self.linux } else { &self.stm };
        if !lines.is_empty() {
            return lines
                .iter()
                .map(String::as_str)
                .collect::<Vec<_>>()
                .join("\n");
        }
        match (linux, self.config.board(), self.config.bench()) {
            (true, true, _) => s::console_waiting_linux(),
            (true, _, _) => s::console_linux_inactive(),
            (false, false, false) => s::console_no_mcu_console(),
            _ => s::console_waiting(),
        }
        .into()
    }
    pub fn byte_rows(&self, review: u64, mcu: bool, linux: bool) -> String {
        // Newest first. An unrecorded span is a line of its own between the
        // transfers on either side of it.
        let mut spans = self.gaps.iter().rev().filter(|g| g.0 <= review).peekable();
        let ms = |tick: u64| tick as f64 / (HZ / 1000.);
        let words = |g: &(u64, Option<u64>)| match g.1 {
            Some(to) => {
                let (from, to) = (format!("{:.3}", ms(g.0)), format!("{:.3}", ms(to)));
                format!("--- {} ---", s::analyzer_not_recorded_range(&from, &to))
            }
            None => format!(
                "--- {} ---",
                s::analyzer_stopped_at(&format!("{:.3}", ms(g.0)))
            ),
        };
        let mut lines = Vec::new();
        for v in self
            .events
            .iter()
            .rev()
            .filter(|v| v.0 <= review && if v.1 >= 10 { linux } else { mcu })
            .take(200)
        {
            while let Some(gap) = spans.next_if(|g| g.0 >= v.0) {
                lines.push(words(gap));
            }
            lines.push(format!(
                "{:10.3} {:16} {:04X} {:04X}   {}",
                v.0 as f64 / (HZ / 1000.),
                channel_name(v.1),
                v.2,
                v.3,
                if matches!(v.1,1..=4|10..=12) && v.2 <= 255 && (v.2 as u8).is_ascii_graphic() {
                    (v.2 as u8) as char
                } else {
                    '.'
                }
            ));
        }
        if lines.is_empty() {
            lines.extend(spans.map(words));
        }
        lines.join("\n")
    }
    pub fn review_tick(&self, position: f64) -> u64 {
        if position >= 1. {
            return u64::MAX;
        }
        let end = self
            .live
            .ticks
            .max(self.events.back().map(|e| e.0).unwrap_or(0));
        let begin = self.events.front().map(|e| e.0).unwrap_or(0).min(end);
        begin + ((end - begin) as f64 * position.max(0.)) as u64
    }
    pub fn lanes(&self, review: u64, span: f64, mcu: bool, linux: bool) -> Vec<Lane> {
        let end = review.min(
            self.live
                .ticks
                .max(self.events.back().map(|e| e.0).unwrap_or(0)),
        );
        let range = ((span * HZ) as u64).max(1);
        let start = end.saturating_sub(range);
        // One pass from the newest row serves every lane: its markers inside
        // the window and its last value. A silent channel is looked up only a
        // bounded distance back, so a long history costs nothing per frame.
        let mut markers: [Vec<(f64, u64)>; CHANNEL_COUNT] = Default::default();
        let mut last: [Option<(u64, u64)>; CHANNEL_COUNT] = Default::default();
        let mut older = 0;
        for e in self.events.iter().rev() {
            if e.0 < start {
                older += 1;
                if older > LOOKBACK {
                    break;
                }
            }
            if e.0 > end || e.1 >= CHANNEL_COUNT {
                continue;
            }
            last[e.1].get_or_insert((e.0, e.2));
            if e.0 >= start {
                markers[e.1].push(((e.0 - start) as f64 / range as f64, e.2));
            }
        }
        let mut lanes = Vec::new();
        for i in 1..CHANNEL_COUNT {
            let name = channel_name(i);
            let available = if i >= 10 {
                linux && self.config.board()
            } else {
                mcu && (self.config.board() || self.config.bench() || i == 8 || i == 9)
            };
            if !available {
                continue;
            }
            lanes.push(Lane {
                channel: i,
                value: last[i]
                    // Not one from before an unrecorded span.
                    .filter(|&(tick, _)| {
                        !self
                            .gaps
                            .iter()
                            .any(|g| g.0 < end && g.1.is_none_or(|to| to > tick))
                    })
                    .map(|(_, value)| value),
                name,
                linux: i >= 10,
                markers: std::mem::take(&mut markers[i]),
                gaps: self
                    .gaps
                    .iter()
                    .filter(|g| g.0 < end && g.1.unwrap_or(end) > start)
                    .map(|g| {
                        let at = |tick: u64| (tick.clamp(start, end) - start) as f64 / range as f64;
                        (at(g.0), at(g.1.unwrap_or(end)))
                    })
                    .collect(),
            });
        }
        lanes
    }
}
impl Session {
    pub fn history_tick(&self, position: f64) -> u64 {
        if position >= 1. {
            return u64::MAX;
        }
        let t = self.view.stats;
        t.first + (t.last.saturating_sub(t.first) as f64 * position.max(0.)) as u64
    }
    pub fn recent(&self, channel: usize) -> String {
        let mut lines = vec![channel_name(channel)];
        lines.extend(
            self.events
                .iter()
                .rev()
                .filter(|v| v.1 == channel)
                .take(7)
                .map(|v| {
                    format!(
                        "{:10.3} ms  {:04X} {:04X}",
                        v.0 as f64 / (HZ / 1000.),
                        v.2,
                        v.3
                    )
                }),
        );
        lines.join("\n")
    }
}
pub struct Plot {
    pub title: String,
    pub samples: Vec<[f64; 2]>,
    pub scale: f64,
}
impl Session {
    pub fn plots(&self, tick: u64, span: u64, sample_count: usize) -> Vec<Plot> {
        let end = tick.min(self.view.stats.last);
        let samples = self
            .view
            .history(end.saturating_sub(span), end, sample_count);
        if samples.len() < 2 {
            return Vec::new();
        }
        let mut plots = Vec::new();

        for (i, name) in [
            s::physics_lane_wheel_speed(),
            s::physics_lane_suspension(),
            s::physics_lane_wheel_load(),
            s::physics_lane_attitude(),
        ]
        .iter()
        .enumerate()
        {
            let pairs: Vec<_> = samples
                .iter()
                .map(|r| match i {
                    0 => [r.speed_l, r.speed_r],
                    1 => [r.spring_l * 1e3, r.spring_r * 1e3],
                    2 => [r.load_l, r.load_r],
                    _ => [r.roll.to_degrees(), r.pitch.to_degrees()],
                })
                .collect();
            let max = pairs.iter().flatten().map(|v| v.abs()).fold(0.01, f64::max);

            plots.push(Plot {
                title: name.clone(),
                samples: pairs,
                scale: max,
            });
        }
        plots
    }
}
use glam::{Mat4, Vec3};
#[derive(Clone, Copy)]
pub struct Floor {
    pub angle: f64,
    pub zoom: f64,
    pub pan: (f64, f64),
    pub iso: bool,
    pub follow: bool,
    pub trail: bool,
    pub rays: bool,
    pub contacts: bool,
    pub coverage: bool,
    pub segments: bool,
    pub map: u32,
    /// Lay the robot's walls and path over the house.
    pub robot: bool,
    /// The renderer draws the trail, rays and robot itself, with depth.
    pub solid: bool,
}
impl Default for Floor {
    fn default() -> Self {
        Self {
            angle: 0.,
            zoom: 1.,
            pan: (0., 0.),
            iso: false,
            follow: false,
            trail: true,
            rays: true,
            contacts: true,
            coverage: false,
            segments: true,
            map: 0,
            robot: false,
            solid: false,
        }
    }
}
pub struct Projection {
    origin: (f64, f64),
    pub z: f64,
    pub angle: f64,
    pub tilt: f64,
    pub rise: f64,
    w: f64,
    h: f64,
}
impl Projection {
    pub fn new(s: &Session, f: Floor, w: f64, h: f64) -> Self {
        let (a, b) = s.plan.extent();
        let angle = f.angle + if f.iso { 0.609 } else { 0. };
        let (sn, cs) = angle.sin_cos();
        let tilt = if f.iso { 0.64 } else { 1. };
        // Reserve the floating layer controls on large scene views only.
        let inset = if w > 535. && h > 175. && f.map != 1 {
            56.
        } else {
            0.
        };
        let z = (((w - 26.) / (cs.abs() * a + sn.abs() * b))
            .min((h - 28. - inset) / (tilt * (sn.abs() * a + cs.abs() * b)))
            * f.zoom)
            .max(0.01);
        let (x, y) = if f.follow && s.live.sequence > 0 {
            (s.live.x, s.live.y)
        } else {
            (a / 2., b / 2.)
        };
        let origin = (
            w / 2. + f.pan.0 - z * (cs * x - sn * y),
            (h + inset) / 2. + f.pan.1 + z * tilt * (sn * x + cs * y),
        );
        Self {
            origin,
            z,
            angle,
            tilt,
            rise: if f.iso { 0.85 } else { 0. },
            w,
            h,
        }
    }
    pub fn at(&self, x: f64, y: f64, z: f64) -> (f64, f64) {
        let (sn, cs) = self.angle.sin_cos();
        (
            self.origin.0 + self.z * (cs * x - sn * y),
            self.origin.1 - self.z * (self.tilt * (sn * x + cs * y) + self.rise * z),
        )
    }
    pub fn matrix(&self) -> Mat4 {
        let (s, c) = self.angle.sin_cos();
        let u = 2. * self.z / self.w;
        let v = 2. * self.z / self.h;
        let a = Vec3::new((c * u) as f32, (-s * u) as f32, 0.);
        let b = Vec3::new(
            (s * v * self.tilt) as f32,
            (c * v * self.tilt) as f32,
            (v * self.rise) as f32,
        );
        let n = -a.cross(b).normalize_or_zero() / 2048.;
        Mat4::from_cols(
            a.extend((self.origin.0 * 2. / self.w - 1.) as f32),
            b.extend((1. - self.origin.1 * 2. / self.h) as f32),
            n.extend(0.),
            glam::Vec4::W,
        )
        .transpose()
    }
}

impl Floor {
    pub fn reset(&mut self) {
        self.zoom = 1.;
        self.pan = (0., 0.);
        self.angle = 0.;
    }
}
impl Projection {
    pub fn direct3d(&self) -> Mat4 {
        let mut matrix = self.matrix();
        // Eight times the shared depth scale still spans 256 m and resolves
        // the small parts of the robot drawn on the floor.
        matrix.z_axis.z *= 8.;
        matrix.x_axis.z *= 8.;
        matrix.y_axis.z *= 8.;
        matrix.w_axis.z = 0.5;
        matrix
    }
}
// Standalone synthetic inputs. These tests never use the local board preset.
pub fn fixture(name: &str) -> Result<Settings> {
    use std::fs;
    if !matches!(name, "native" | "bench" | "echo") {
        return Err(s::fault_unknown_synthetic_probe());
    }
    let mut cfg = Settings::example();
    let temp = crate::check_output().join("desktop-checks").join(format!(
        "{name}-{}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    fs::create_dir_all(&temp).map_err(|e| e.to_string())?;
    if name == "native" {
        cfg.record = temp.join("native.tlm");
        return Ok(cfg);
    }
    cfg.flash = temp.join("flash.bin");
    let mut code = Vec::new();
    for x in [0x2000ff00u32, 0x08000009] {
        code.extend_from_slice(&x.to_le_bytes());
    }
    if name == "echo" {
        for x in [
            0x4803u16, 0x4904, 0x6001, 0x4804, 0x4904, 0x60c1, 0xe008, 0xbf00,
        ] {
            code.extend_from_slice(&x.to_le_bytes());
        }
        for x in [0x40021018u32, 0x4000, 0x40013800, 0x2008] {
            code.extend_from_slice(&x.to_le_bytes());
        }
        for &v in b"Rockrobo board initialization has finished\n" {
            code.extend_from_slice(&[v, 0x21, 0x41, 0x60]);
        }
        cfg.kernel = temp.join("echo.bin");
        cfg.boot = temp.clone();
        let image: Vec<u8> = [
            0xE3081000u32,
            0xE34011C2,
            0xE5912014,
            0xE3120001,
            0x0AFFFFFC,
            0xE5910000,
            0xE350000D,
            0x03A0000A,
            0xE5810000,
            0xEAFFFFF7,
        ]
        .into_iter()
        .flat_map(u32::to_le_bytes)
        .collect();
        fs::write(&cfg.kernel, image).map_err(|e| e.to_string())?;
        fs::create_dir(temp.join("app")).map_err(|e| e.to_string())?;
        for (file, data) in [
            ("app/start", b"exit 0\n".to_vec()),
            ("params", vec![0; 52]),
            ("fex.bin", vec![0; 4]),
            (
                "flat.cpio",
                format!("070701{}0000000500000000init\0\0", "0".repeat(88)).into_bytes(),
            ),
        ] {
            fs::write(temp.join(file), data).map_err(|e| e.to_string())?;
        }
        cfg.record = temp.join("board.tlm");
        cfg.power = true;
    }
    code.extend_from_slice(&0xe7feu16.to_le_bytes());
    fs::write(&cfg.flash, code).map_err(|e| e.to_string())?;
    Ok(cfg)
}
