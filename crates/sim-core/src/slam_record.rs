// SPDX-License-Identifier: Apache-2.0
//! "slam-record v1": what the robot's Linux board receives (LDS packets and
//! the MCU's reports), with the true pose beside it for evaluation. The
//! format is documented in `docs/internal/slam-record-format.md`.
//!
//! [`Recorder`] is fed by the board loop (`r16.rs`) and only formats and
//! writes; it never feeds anything back into the run. [`read`] parses a
//! recording into typed records.

#![cfg_attr(not(test), allow(dead_code))]

use s50_protocol::{Decoder, Tlv7};
use std::collections::{BTreeMap, VecDeque};
use std::fmt::Write as _;
use std::io::Write;

pub const MAGIC: &str = "# slam-record v1";
/// An LDS packet on the wire.
pub const PACKET: usize = 22;
const SYNC: u8 = 0xfa;
const FIRST_SLOT: u8 = 0xa0;
const SLOTS: u8 = 90;
/// MCU ticks per AP tick (72 MHz against 24 MHz).
const RATIO: i128 = 3;
/// Pose samples kept for interpolation.
const HISTORY: usize = 512;

// ── Data ────────────────────────────────────────────────────────────

#[derive(Clone, Debug, PartialEq)]
pub struct LdsSample {
    /// Low 14 bits of the distance word, mm from the lens.
    pub distance_mm: u16,
    pub strength: u16,
    /// The two top bits of the distance word: bit 1 = invalid (bit 15),
    /// bit 0 = strength warning (bit 14).
    pub flags: u8,
}

impl LdsSample {
    pub fn valid(&self) -> bool {
        self.flags & 2 == 0 && self.distance_mm > 0
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct LdsPacket {
    pub tick: u64,
    /// Byte 1 less 0xA0: the packet holds bins `4 * slot` to `4 * slot + 3`.
    pub slot: u8,
    /// Turntable speed in 1/64 rpm.
    pub speed_q6: u16,
    pub samples: [LdsSample; 4],
    pub checksum: u16,
    /// Simulator-side knowledge, evaluation only: the AP tick at which each
    /// sample was taken. Zero when the recorder did not have it.
    pub sim_sample_ticks: [i64; 4],
    pub raw: [u8; PACKET],
}

#[derive(Clone, Debug, PartialEq)]
pub struct MotionReport {
    pub tick: u64,
    pub accel: [f32; 3],
    pub gyro: [f32; 3],
    pub quat_xyzw: [f32; 4],
    pub wheels: [i32; 2],
    pub filtered_mean_counts: f32,
    pub mcu_ms: u64,
    pub unknown_52: [u8; 4],
}

#[derive(Clone, Debug, PartialEq)]
pub struct OtherTlv {
    pub tick: u64,
    pub kind: u8,
    pub payload: Vec<u8>,
}

/// Ground truth. An estimator may not read it.
#[derive(Clone, Debug, PartialEq)]
pub struct Truth {
    pub tick: u64,
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Record {
    Lds(LdsPacket),
    Motion(MotionReport),
    Tlv(OtherTlv),
    Truth(Truth),
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Dataset {
    pub header: BTreeMap<String, String>,
    pub records: Vec<Record>,
}

impl Dataset {
    pub fn lds(&self) -> impl Iterator<Item = &LdsPacket> {
        self.records.iter().filter_map(|r| if let Record::Lds(p) = r { Some(p) } else { None })
    }
    pub fn motion(&self) -> impl Iterator<Item = &MotionReport> {
        self.records.iter().filter_map(|r| if let Record::Motion(p) = r { Some(p) } else { None })
    }
    pub fn other(&self) -> impl Iterator<Item = &OtherTlv> {
        self.records.iter().filter_map(|r| if let Record::Tlv(p) = r { Some(p) } else { None })
    }
    pub fn truth(&self) -> impl Iterator<Item = &Truth> {
        self.records.iter().filter_map(|r| if let Record::Truth(p) = r { Some(p) } else { None })
    }
}

// ── Packet codec (the wire layout of `r16.rs::encode_lds`) ──────────

/// Decode a 22-byte packet's fields. Does not check the checksum.
pub fn decode_packet(raw: &[u8; PACKET], tick: u64, sim: [i64; 4]) -> Result<LdsPacket, String> {
    if raw[0] != SYNC {
        return Err(format!("packet starts with {:#04x}, not 0xfa", raw[0]));
    }
    let slot = raw[1].wrapping_sub(FIRST_SLOT);
    if slot >= SLOTS {
        return Err(format!("packet index byte {:#04x} is outside 0xa0..=0xf9", raw[1]));
    }
    let word = |at: usize| u16::from_le_bytes([raw[at], raw[at + 1]]);
    let samples = std::array::from_fn(|i| {
        let d = word(4 + 4 * i);
        LdsSample { distance_mm: d & 0x3fff, strength: word(6 + 4 * i), flags: (d >> 14) as u8 }
    });
    Ok(LdsPacket { tick, slot, speed_q6: word(2), samples, checksum: word(20), sim_sample_ticks: sim, raw: *raw })
}

fn encode_packet(p: &LdsPacket) -> [u8; PACKET] {
    let mut raw = [0u8; PACKET];
    raw[0] = SYNC;
    raw[1] = FIRST_SLOT + p.slot;
    raw[2..4].copy_from_slice(&p.speed_q6.to_le_bytes());
    for (i, s) in p.samples.iter().enumerate() {
        let d = (s.distance_mm & 0x3fff) | (u16::from(s.flags & 3) << 14);
        raw[4 + 4 * i..6 + 4 * i].copy_from_slice(&d.to_le_bytes());
        raw[6 + 4 * i..8 + 4 * i].copy_from_slice(&s.strength.to_le_bytes());
    }
    raw[20..].copy_from_slice(&p.checksum.to_le_bytes());
    raw
}

fn hex(bytes: &[u8]) -> String {
    let mut s = String::with_capacity(bytes.len() * 2);
    for b in bytes {
        let _ = write!(s, "{b:02x}");
    }
    s
}

fn unhex(text: &str) -> Result<Vec<u8>, String> {
    if text.len() % 2 != 0 || !text.is_ascii() {
        return Err(format!("bad hex '{text}'"));
    }
    (0..text.len() / 2)
        .map(|i| u8::from_str_radix(&text[2 * i..2 * i + 2], 16).map_err(|_| format!("bad hex '{text}'")))
        .collect()
}

// ── Formatting ──────────────────────────────────────────────────────

/// Header values may not hold spaces: `%` and whitespace are `%XX`.
fn escape(value: &str) -> String {
    let mut s = String::new();
    for c in value.chars() {
        if c == '%' || c.is_whitespace() || c.is_control() {
            let mut buf = [0u8; 4];
            for b in c.encode_utf8(&mut buf).bytes() {
                let _ = write!(s, "%{b:02X}");
            }
        } else {
            s.push(c);
        }
    }
    s
}

fn unescape(value: &str) -> Result<String, String> {
    let bytes = value.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' {
            let h = value.get(i + 1..i + 3).ok_or("truncated %-escape")?;
            out.push(u8::from_str_radix(h, 16).map_err(|_| "bad %-escape")?);
            i += 3;
        } else {
            out.push(bytes[i]);
            i += 1;
        }
    }
    String::from_utf8(out).map_err(|_| "escaped value is not UTF-8".into())
}

/// The `H` lines: each inner list is one line of `key=value` pairs.
pub fn format_header(lines: &[Vec<(String, String)>]) -> String {
    let mut text = format!("{MAGIC}\n");
    for line in lines {
        text.push('H');
        for (k, v) in line {
            let _ = write!(text, " {k}={}", escape(v));
        }
        text.push('\n');
    }
    text
}

pub fn format_lds(p: &LdsPacket) -> String {
    let mut s = format!("L {} slot {} speed_q6 {}", p.tick, p.slot, p.speed_q6);
    for x in &p.samples {
        let _ = write!(s, " {} {} {}", x.distance_mm, x.strength, x.flags);
    }
    let [a, b, c, d] = p.sim_sample_ticks;
    let _ = write!(s, " check {} sim_sample_ticks {a} {b} {c} {d} raw {}", p.checksum, hex(&p.raw));
    s
}

pub fn format_motion(m: &MotionReport) -> String {
    let [ax, ay, az] = m.accel;
    let [gx, gy, gz] = m.gyro;
    let [qx, qy, qz, qw] = m.quat_xyzw;
    let [wa, wb] = m.wheels;
    format!(
        "M {} accel {ax} {ay} {az} gyro {gx} {gy} {gz} quat {qx} {qy} {qz} {qw} wheels {wa} {wb} \
         mean {} mcu_ms {} unk52 {}",
        m.tick,
        m.filtered_mean_counts,
        m.mcu_ms,
        hex(&m.unknown_52)
    )
}

pub fn format_tlv(t: &OtherTlv) -> String {
    format!("E {} {} {}", t.tick, t.kind, hex(&t.payload))
}

pub fn format_truth(t: &Truth) -> String {
    format!("T {} {} {} {}", t.tick, t.x_m, t.y_m, t.yaw_rad)
}

// ── Recorder ────────────────────────────────────────────────────────

/// The two clocks of the board loop: AP tick and MCU tick of the same
/// instant (the first AP link), as the run's `CLOCK` line gives them.
#[derive(Clone, Copy, Debug)]
pub struct Epochs {
    pub ap: u64,
    pub mcu: u64,
}

impl Epochs {
    fn mcu_of(self, ap_tick: u64) -> i128 {
        i128::from(self.mcu) + RATIO * (i128::from(ap_tick) - i128::from(self.ap))
    }
    fn ap_of(self, mcu_tick: u64) -> i64 {
        let d = i128::from(mcu_tick) - i128::from(self.mcu);
        (i128::from(self.ap) + (d + d.signum() * RATIO / 2) / RATIO) as i64
    }
}

/// Counts of what was written, for the footer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    pub lds: u64,
    pub motion: u64,
    pub other: u64,
    pub truth: u64,
    /// Packets delivered after the newest pose seen (the pose is then the
    /// newest one, not an interpolation).
    pub pose_late: u64,
    /// Packets with no pose at all (no `T` line).
    pub pose_missing: u64,
}

pub struct Recorder<W: Write> {
    out: W,
    packet: Vec<u8>,
    mcu: Decoder,
    /// MCU tick and axle pose `[x, y, yaw]` as the engine observed them.
    poses: VecDeque<(u64, [f64; 3])>,
    sample_ticks: VecDeque<[u64; 4]>,
    error: Option<String>,
    pub counts: Counts,
}

impl<W: Write> Recorder<W> {
    pub fn new(mut out: W, header: &[Vec<(String, String)>]) -> Result<Self, String> {
        out.write_all(format_header(header).as_bytes()).map_err(|e| e.to_string())?;
        Ok(Self {
            out,
            packet: Vec::with_capacity(PACKET),
            mcu: Decoder::default(),
            poses: VecDeque::new(),
            sample_ticks: VecDeque::new(),
            error: None,
            counts: Counts::default(),
        })
    }

    fn line(&mut self, text: &str) {
        if self.error.is_none() {
            if let Err(e) = writeln!(self.out, "{text}") {
                self.error = Some(e.to_string());
            }
        }
    }

    /// The true axle pose the engine observed at MCU tick `mcu_tick`.
    pub fn pose(&mut self, mcu_tick: u64, pose: [f64; 3]) {
        if self.poses.len() == HISTORY {
            self.poses.pop_front();
        }
        self.poses.push_back((mcu_tick, pose));
    }

    /// MCU ticks of the four samples of a packet the board has just
    /// encoded, in the order the packets will be delivered.
    pub fn sample_ticks(&mut self, ticks: [u64; 4]) {
        self.sample_ticks.push_back(ticks);
    }

    /// The pose at `mcu_tick`: interpolated between the two observations
    /// around it, or the nearest one outside them. True when it was later
    /// than every observation.
    fn pose_at(&self, mcu_tick: i128) -> Option<([f64; 3], bool)> {
        let (&(t0, p0), &(t1, p1)) = (self.poses.front()?, self.poses.back()?);
        if mcu_tick <= i128::from(t0) {
            return Some((p0, false));
        }
        if mcu_tick >= i128::from(t1) {
            return Some((p1, mcu_tick > i128::from(t1)));
        }
        let at = self.poses.partition_point(|&(t, _)| i128::from(t) <= mcu_tick);
        let (ta, pa) = self.poses[at - 1];
        let (tb, pb) = self.poses[at];
        let f = (mcu_tick - i128::from(ta)) as f64 / (i128::from(tb) - i128::from(ta)) as f64;
        let turn = (pb[2] - pa[2] + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
        Some(([pa[0] + f * (pb[0] - pa[0]), pa[1] + f * (pb[1] - pa[1]), pa[2] + f * turn], false))
    }

    /// One byte went into the AP's LiDAR UART receive FIFO at AP `tick`.
    pub fn lds_byte(&mut self, tick: u64, byte: u8, clock: Epochs) {
        if self.packet.is_empty() && byte != SYNC {
            return;
        }
        self.packet.push(byte);
        if self.packet.len() < PACKET {
            return;
        }
        let raw: [u8; PACKET] = self.packet[..].try_into().expect("22 bytes");
        self.packet.clear();
        let sim = self.sample_ticks.pop_front().map_or([0; 4], |t| t.map(|m| clock.ap_of(m)));
        let Ok(packet) = decode_packet(&raw, tick, sim) else { return };
        self.line(&format_lds(&packet));
        self.counts.lds += 1;
        match self.pose_at(clock.mcu_of(tick)) {
            Some(([x_m, y_m, yaw_rad], late)) => {
                self.counts.pose_late += u64::from(late);
                self.line(&format_truth(&Truth { tick, x_m, y_m, yaw_rad }));
                self.counts.truth += 1;
            }
            None => self.counts.pose_missing += 1,
        }
    }

    /// One byte went into the AP's MCU UART receive FIFO at AP `tick`.
    pub fn mcu_byte(&mut self, tick: u64, byte: u8) {
        let Some(frame) = self.mcu.push(byte) else { return };
        if frame.is_special() {
            return;
        }
        for tlv in frame.tlvs() {
            match (tlv.kind, Tlv7::decode(tlv.value)) {
                (7, Some(r)) => {
                    let m = MotionReport {
                        tick,
                        accel: r.accel_xyz,
                        gyro: r.gyro_xyz,
                        quat_xyzw: r.quaternion_xyzw,
                        wheels: r.wheels,
                        filtered_mean_counts: r.filtered_mean_counts,
                        mcu_ms: r.mcu_ms,
                        unknown_52: r.unknown_52,
                    };
                    self.line(&format_motion(&m));
                    self.counts.motion += 1;
                }
                (kind, _) => {
                    let t = OtherTlv { tick, kind, payload: tlv.value.to_vec() };
                    self.line(&format_tlv(&t));
                    self.counts.other += 1;
                }
            }
        }
    }

    /// Write the footer and flush. Reports the first write error, if any.
    pub fn finish(&mut self) -> Result<(), String> {
        let c = self.counts;
        let footer = format!(
            "# end L={} M={} E={} T={} pose_late={} pose_missing={}",
            c.lds, c.motion, c.other, c.truth, c.pose_late, c.pose_missing
        );
        self.line(&footer);
        if let Some(e) = self.error.take() {
            return Err(format!("slam record: {e}"));
        }
        self.out.flush().map_err(|e| format!("slam record: {e}"))
    }
}

// ── The robot model's numbers, for the header ───────────────────────

/// The `H` lines for a robot model and the scene file's base name.
/// Everything comes from the model's public data (`robot::Robot`,
/// `lidar::Sensor`, `lidar::PHASE`). The sector rule is
/// `Sensor::sector_step`; only its time constant is written.
pub fn header_for(robot: &crate::robot::Robot, model: &str, scene: &str) -> Vec<Vec<(String, String)>> {
    let kv = |pairs: Vec<(&str, String)>| -> Vec<(String, String)> {
        pairs.into_iter().map(|(k, v)| (k.to_string(), v)).collect()
    };
    let mut lines = vec![kv(vec![
        ("model", model.to_string()),
        ("scene", scene.to_string()),
        ("ap_hz", "24000000".into()),
        ("mcu_hz", "72000000".into()),
    ])];
    let s = robot.scanner();
    if let Some(lds) = robot.model.sensors.iter().find(|x| x.name == "lds") {
        let link = robot.model.links[lds.link].pose;
        // Along the chassis axes, from the axle midpoint (the pose origin).
        let axle_x = (robot.model.joints.iter().find(|j| j.name == "drive_left").map_or(0.0, |j| j.origin[0])
            + robot.model.joints.iter().find(|j| j.name == "drive_right").map_or(0.0, |j| j.origin[0]))
            / 2.0;
        lines.push(kv(vec![
            ("lds_x_m", format!("{}", s.forward)),
            ("lds_y_m", format!("{}", link[1] + lds.pose[1])),
            ("lds_z_m", format!("{}", link[2] + lds.pose[2])),
            ("lds_model_x_m", format!("{}", link[0] + lds.pose[0] - axle_x)),
        ]));
    }
    lines.push(kv(vec![
        ("lds_enabled", format!("{}", u8::from(s.enabled))),
        ("lds_rotation", "clockwise".into()),
        ("lds_phase_rad", format!("{}", crate::lidar::PHASE)),
        ("lds_bins", format!("{}", s.bins)),
        ("lds_rev_per_s", format!("{}", s.hz)),
        ("lds_range_min_m", format!("{}", s.range_min)),
        ("lds_range_max_m", format!("{}", s.range)),
        ("lds_lens_radius_m", format!("{}", s.lens[0])),
        ("lds_lens_tilt_rad", format!("{}", s.lens[1])),
        ("lds_sector_time_s", format!("{}", s.sector_time)),
    ]));
    let joint = |name: &str| robot.model.joints.iter().find(|j| j.name == name);
    if let (Some(l), Some(r)) = (joint("drive_left"), joint("drive_right")) {
        let per_count = |j: &crate::robot::Joint, ticks: f64| {
            robot.model.links[j.child].collisions.iter().find_map(|c| match (c.name.as_str(), c.shape) {
                ("tyre", crate::robot::Shape::Cylinder { radius, .. }) => Some(std::f64::consts::TAU * radius / ticks),
                _ => None,
            })
        };
        let [tl, tr] = robot.model.encoder_ticks;
        let mut pairs = vec![("wheel_track_m", format!("{}", (l.origin[1] - r.origin[1]).abs()))];
        if let (Some(a), Some(b)) = (per_count(l, tl), per_count(r, tr)) {
            pairs.push(("wheel_left_m_per_count", format!("{a}")));
            pairs.push(("wheel_right_m_per_count", format!("{b}")));
        }
        pairs.push(("encoder_counts_per_rev", format!("{tl} {tr}")));
        lines.push(kv(pairs));
    }
    lines
}

// ── Reader ──────────────────────────────────────────────────────────

struct Fields<'a> {
    it: std::str::SplitWhitespace<'a>,
}

impl<'a> Fields<'a> {
    fn next(&mut self, what: &str) -> Result<&'a str, String> {
        self.it.next().ok_or_else(|| format!("missing {what}"))
    }
    fn num<T: std::str::FromStr>(&mut self, what: &str) -> Result<T, String> {
        let t = self.next(what)?;
        t.parse().map_err(|_| format!("bad {what} '{t}'"))
    }
    fn word(&mut self, expect: &str) -> Result<(), String> {
        let t = self.next(expect)?;
        if t == expect { Ok(()) } else { Err(format!("expected '{expect}', found '{t}'")) }
    }
    fn array<T: std::str::FromStr + Copy + Default, const N: usize>(&mut self, what: &str) -> Result<[T; N], String> {
        let mut out = [T::default(); N];
        for v in &mut out {
            *v = self.num(what)?;
        }
        Ok(out)
    }
    fn end(&mut self) -> Result<(), String> {
        match self.it.next() {
            None => Ok(()),
            Some(extra) => Err(format!("unexpected extra field '{extra}'")),
        }
    }
}

fn parse_lds(f: &mut Fields) -> Result<LdsPacket, String> {
    let tick = f.num("tick")?;
    f.word("slot")?;
    let slot: u8 = f.num("slot")?;
    f.word("speed_q6")?;
    let speed_q6: u16 = f.num("speed")?;
    let mut samples = Vec::new();
    for _ in 0..4 {
        let distance_mm: u16 = f.num("distance")?;
        let strength = f.num("strength")?;
        let flags: u8 = f.num("flags")?;
        if distance_mm > 0x3fff || flags > 3 {
            return Err("distance above 14 bits or flags above 3".into());
        }
        samples.push(LdsSample { distance_mm, strength, flags });
    }
    f.word("check")?;
    let checksum = f.num("checksum")?;
    f.word("sim_sample_ticks")?;
    let sim_sample_ticks = f.array("sample tick")?;
    f.word("raw")?;
    let raw = unhex(f.next("raw hex")?)?;
    f.end()?;
    let raw: [u8; PACKET] = raw.try_into().map_err(|_| format!("raw is not {PACKET} bytes"))?;
    let packet = LdsPacket { tick, slot, speed_q6, samples: samples.try_into().unwrap(), checksum, sim_sample_ticks, raw };
    if encode_packet(&packet) != raw || slot >= SLOTS {
        return Err("fields disagree with the raw bytes".into());
    }
    Ok(packet)
}

fn parse_motion(f: &mut Fields) -> Result<MotionReport, String> {
    let tick = f.num("tick")?;
    f.word("accel")?;
    let accel = f.array("accel")?;
    f.word("gyro")?;
    let gyro = f.array("gyro")?;
    f.word("quat")?;
    let quat_xyzw = f.array("quat")?;
    f.word("wheels")?;
    let wheels = f.array("wheels")?;
    f.word("mean")?;
    let filtered_mean_counts = f.num("mean")?;
    f.word("mcu_ms")?;
    let mcu_ms = f.num("mcu_ms")?;
    f.word("unk52")?;
    let unk = unhex(f.next("unk52")?)?;
    f.end()?;
    let unknown_52: [u8; 4] = unk.try_into().map_err(|_| "unk52 is not 4 bytes".to_string())?;
    Ok(MotionReport { tick, accel, gyro, quat_xyzw, wheels, filtered_mean_counts, mcu_ms, unknown_52 })
}

/// Parse a recording. Errors name the 1-based line.
pub fn read(text: &str) -> Result<Dataset, String> {
    let mut set = Dataset::default();
    for (i, line) in text.lines().enumerate() {
        let at = |e: String| format!("line {}: {e}", i + 1);
        if i == 0 {
            if line != MAGIC {
                return Err(at(format!("expected '{MAGIC}'")));
            }
            continue;
        }
        if line.trim().is_empty() || line.starts_with('#') {
            continue;
        }
        let mut f = Fields { it: line.split_whitespace() };
        let kind = f.next("record type").map_err(at)?;
        let result: Result<(), String> = (|| {
            match kind {
                "H" => {
                    for pair in f.it.by_ref() {
                        let (k, v) = pair.split_once('=').ok_or_else(|| format!("'{pair}' is not key=value"))?;
                        if set.header.insert(k.to_string(), unescape(v)?).is_some() {
                            return Err(format!("duplicate header key '{k}'"));
                        }
                    }
                }
                "L" => set.records.push(Record::Lds(parse_lds(&mut f)?)),
                "M" => set.records.push(Record::Motion(parse_motion(&mut f)?)),
                "E" => {
                    let tick = f.num("tick")?;
                    let kind = f.num("tlv kind")?;
                    let payload = unhex(f.next("payload")?)?;
                    f.end()?;
                    set.records.push(Record::Tlv(OtherTlv { tick, kind, payload }));
                }
                "T" => {
                    let tick = f.num("tick")?;
                    let [x_m, y_m, yaw_rad] = f.array("pose")?;
                    f.end()?;
                    set.records.push(Record::Truth(Truth { tick, x_m, y_m, yaw_rad }));
                }
                other => return Err(format!("unknown record type '{other}'")),
            }
            Ok(())
        })();
        result.map_err(at)?;
    }
    if text.is_empty() {
        return Err("line 1: empty file".into());
    }
    Ok(set)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn packet(slot: u8) -> LdsPacket {
        let samples = [(1234, 120, 0), (0, 0, 2), (16383, 7, 1), (500, 120, 0)]
            .map(|(distance_mm, strength, flags)| LdsSample { distance_mm, strength, flags });
        let mut p = LdsPacket {
            tick: 1000,
            slot,
            speed_q6: 19200,
            samples,
            checksum: 0x1234,
            sim_sample_ticks: [990, 1003, 1017, 1030],
            raw: [0; PACKET],
        };
        p.raw = encode_packet(&p);
        p
    }

    fn tlv_frame(kind: u8, value: &[u8]) -> Vec<u8> {
        let mut tlvs = vec![kind, value.len() as u8];
        tlvs.extend_from_slice(value);
        s50_protocol::encode(&tlvs)
    }

    fn tlv7(seed: f32, wheels: [i32; 2], ms: u64) -> Vec<u8> {
        let mut v = Vec::new();
        for x in [seed, 2.0 * seed, 9.81, 0.01, -0.02, 0.5, 0.0, 0.0, 0.25, 0.75] {
            v.extend_from_slice(&x.to_le_bytes());
        }
        for w in wheels {
            v.extend_from_slice(&w.to_le_bytes());
        }
        v.extend_from_slice(&1.5f32.to_le_bytes());
        v.extend_from_slice(&[1, 2, 3, 4]);
        v.extend_from_slice(&ms.to_le_bytes());
        assert_eq!(v.len(), 64);
        v
    }

    fn header() -> Vec<Vec<(String, String)>> {
        vec![vec![("model".into(), "toy_bot".into()), ("scene".into(), "my house.json".into())]]
    }

    #[test]
    fn every_record_type_round_trips() {
        let clock = Epochs { ap: 100, mcu: 600 };
        let mut rec = Recorder::new(Vec::new(), &header()).unwrap();
        rec.pose(600, [1.0, 2.0, 0.1]);
        rec.pose(900, [2.0, 3.0, 0.3]);
        rec.sample_ticks([630, 640, 650, 660]);
        for b in packet(7).raw {
            rec.lds_byte(150, b, clock);
        }
        let mut wire = tlv_frame(7, &tlv7(0.1, [10, -20], 40));
        wire.extend(tlv_frame(3, &[1, 0xaa, 0xa9]));
        for b in wire {
            rec.mcu_byte(160, b);
        }
        rec.finish().unwrap();
        let text = String::from_utf8(rec.out.clone()).unwrap();
        let set = read(&text).unwrap();
        assert_eq!(set.header["scene"], "my house.json");
        let l = set.lds().next().unwrap();
        assert_eq!((l.tick, l.slot, l.samples[2].flags), (150, 7, 1));
        // MCU ticks 630..660 are AP ticks 110..120 against epochs (100, 600).
        assert_eq!(l.sim_sample_ticks, [110, 113, 117, 120]);
        let m = set.motion().next().unwrap();
        assert_eq!((m.tick, m.wheels, m.mcu_ms, m.unknown_52), (160, [10, -20], 40, [1, 2, 3, 4]));
        assert_eq!(m.accel, [0.1, 0.2, 9.81]);
        assert_eq!(m.quat_xyzw, [0.0, 0.0, 0.25, 0.75]);
        let e = set.other().next().unwrap();
        assert_eq!((e.tick, e.kind, e.payload.clone()), (160, 3, vec![1, 0xaa, 0xa9]));
        // AP tick 150 is MCU tick 750: halfway between the two poses.
        let t = set.truth().next().unwrap();
        assert_eq!((t.tick, t.x_m, t.y_m), (150, 1.5, 2.5));
        assert!((t.yaw_rad - 0.2).abs() < 1e-12);
        // Writing what was read gives the same text, record by record.
        let mut again = vec![MAGIC.to_string()];
        for r in &set.records {
            again.push(match r {
                Record::Lds(p) => format_lds(p),
                Record::Motion(p) => format_motion(p),
                Record::Tlv(p) => format_tlv(p),
                Record::Truth(p) => format_truth(p),
            });
        }
        let body: Vec<&str> = text.lines().filter(|l| !l.starts_with('H') && !l.starts_with("# end")).collect();
        assert_eq!(again, body);
        assert!(text.ends_with("# end L=1 M=1 E=1 T=1 pose_late=0 pose_missing=0\n"));
    }

    #[test]
    fn hand_written_sample_reads() {
        let p = packet(0);
        let text = format!(
            "{MAGIC}\nH model=x ap_hz=24000000\nH scene=a%20b\n# note\n\n{}\nT 1000 0.5 -0.25 3.5\n",
            format_lds(&p)
        );
        let set = read(&text).unwrap();
        assert_eq!(set.header["scene"], "a b");
        assert_eq!(set.records.len(), 2);
        assert!(set.lds().next().unwrap().samples[0].valid());
        assert!(!set.lds().next().unwrap().samples[1].valid());
    }

    #[test]
    fn errors_name_the_line() {
        let good = format_lds(&packet(1));
        let cases = [
            (format!("{MAGIC}\nX 1 2\n"), "line 2: unknown record type"),
            (format!("{MAGIC}\nT 1 2\n"), "line 2: missing pose"),
            (format!("{MAGIC}\nH a=1\nH a=2\n"), "line 3: duplicate header key"),
            (format!("{MAGIC}\n{}\n", good.replace("raw fa", "raw fb")), "line 2: "),
            (format!("{MAGIC}\n\n{}\n", good.replace("slot 1", "slot 2")), "line 3: fields disagree"),
            ("# slam-record v0\n".to_string(), "line 1: expected"),
            (format!("{MAGIC}\nE 1 2 zz\n"), "line 2: bad hex"),
            (format!("{MAGIC}\nT 1 2 3 4 5\n"), "line 2: unexpected extra field"),
        ];
        for (text, want) in cases {
            let e = read(&text).unwrap_err();
            assert!(e.starts_with(want), "{e} / {want}");
        }
    }

    #[test]
    fn f32_and_f64_print_exactly() {
        let m = MotionReport {
            tick: 1,
            accel: [0.1, f32::MIN_POSITIVE, -3.4e38],
            gyro: [1e-7, 0.3, -0.0],
            quat_xyzw: [0.1, 0.2, 0.3, 0.9],
            wheels: [i32::MIN, i32::MAX],
            filtered_mean_counts: 1.0 / 3.0,
            mcu_ms: u64::MAX,
            unknown_52: [0; 4],
        };
        let set = read(&format!("{MAGIC}\n{}\n{}\n", format_motion(&m), format_truth(&Truth { tick: 2, x_m: 0.1 + 0.2, y_m: 1e-300, yaw_rad: -7.0 }))).unwrap();
        assert_eq!(set.motion().next().unwrap(), &m);
        assert_eq!(set.truth().next().unwrap().x_m, 0.1 + 0.2);
    }

    #[test]
    fn recorder_resyncs_and_skips_special_frames() {
        let clock = Epochs { ap: 0, mcu: 0 };
        let mut rec = Recorder::new(Vec::new(), &header()).unwrap();
        for b in [1u8, 2, 3].into_iter().chain(packet(2).raw).chain(packet(3).raw) {
            rec.lds_byte(5, b, clock);
        }
        assert_eq!((rec.counts.lds, rec.counts.pose_missing), (2, 2));
        for b in [0xaa, 3, 0, 0xf7, 0x01, 0x5e, 0x00] {
            rec.mcu_byte(5, b);
        }
        assert_eq!(rec.counts.other + rec.counts.motion, 0);
    }

    /// The header of the built-in model carries the numbers the scene-frame
    /// geometry needs, and the packet geometry matches `Lidar`: bin `n` of a
    /// scanner heading `yaw` leaves at `yaw - phase - n degrees` (clockwise).
    #[test]
    fn header_of_the_selected_model() {
        let robot = crate::robot::active();
        let lines = header_for(robot, "m", "scene.json");
        let keys: BTreeMap<_, _> = lines.iter().flatten().cloned().collect();
        let num = |k: &str| keys[k].parse::<f64>().unwrap();
        assert_eq!(num("lds_bins"), 360.0);
        assert_eq!(keys["lds_rotation"], "clockwise");
        assert!(num("wheel_track_m") > 0.1 && num("wheel_left_m_per_count") > 0.0);
        assert_eq!(num("lds_x_m"), robot.scanner().forward);
        // Bins turn clockwise: successive bins of a still robot in an open
        // room end at decreasing world angles.
        let grid = ".".repeat(40 * 40);
        let lidar = crate::lidar::Lidar::new(40, 40, 0.5, &grid, [0.0; 3], 0, [10.0, 10.0, 0.0])
            .unwrap()
            .with_sensor(robot.scanner());
        let mut out = String::new();
        lidar.preview(&mut out);
        let rays: Vec<Vec<f64>> = out
            .trim_matches(|c| c == '[' || c == ']')
            .split("],[")
            .map(|r| r.split(',').map(|v| v.parse().unwrap()).collect())
            .collect();
        let angle = |n: usize| (rays[n][5] - rays[n][3]).atan2(rays[n][4] - rays[n][2]);
        let step = (angle(1) - angle(0) + std::f64::consts::TAU).rem_euclid(std::f64::consts::TAU);
        assert!(step > std::f64::consts::PI, "bins must turn clockwise, step {step}");
    }

    /// Reproject recorded scans into the scene frame, for the geometry
    /// check of the format document. Runs only when `SLAM_REPROJECT_IN` names
    /// a recording; writes `SLAM_REPROJECT_OUT` (CSV scan,variant,x,y,range).
    /// The sensor is rebuilt from the header alone; the packets' own speed
    /// field gives the head's rate. Variants: `all` (per-sample pose from the
    /// simulator-side sample ticks, sector skew, lens), `packet_pose` (one
    /// pose per packet), `scan_pose` (one pose per turn), `no_sector`,
    /// `no_lens`, `none` (neither) - all but the pose ones use the per-sample pose.
    #[test]
    fn reproject_recorded_scans() {
        let Ok(input) = std::env::var("SLAM_REPROJECT_IN") else { return };
        let out = std::env::var("SLAM_REPROJECT_OUT").unwrap();
        let scans: usize = std::env::var("SLAM_REPROJECT_SCANS").ok().and_then(|v| v.parse().ok()).unwrap_or(12);
        let set = read(&std::fs::read_to_string(input).unwrap()).unwrap();
        let h = |k: &str| set.header[k].parse::<f64>().unwrap();
        let sensor = crate::lidar::Sensor {
            enabled: true,
            forward: h("lds_x_m"),
            range: h("lds_range_max_m"),
            range_min: h("lds_range_min_m"),
            hz: h("lds_rev_per_s"),
            bins: h("lds_bins") as u64,
            lens: [h("lds_lens_radius_m"), h("lds_lens_tilt_rad")],
            sector_time: h("lds_sector_time_s"),
        };
        assert_eq!(h("lds_phase_rad"), crate::lidar::PHASE);
        let truth: Vec<&Truth> = set.truth().collect();
        let packets: Vec<&LdsPacket> = set.lds().collect();
        // Pose at an AP tick, from the T records (heading unwrapped by the shortest turn).
        let pose = |tick: i64| -> [f64; 3] {
            let at = truth.partition_point(|t| (t.tick as i64) <= tick).clamp(1, truth.len() - 1);
            let (a, b) = (truth[at - 1], truth[at]);
            let f = ((tick - a.tick as i64) as f64 / (b.tick as i64 - a.tick as i64).max(1) as f64).clamp(0.0, 1.0);
            let turn = (b.yaw_rad - a.yaw_rad + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
            [a.x_m + f * (b.x_m - a.x_m), a.y_m + f * (b.y_m - a.y_m), a.yaw_rad + f * turn]
        };
        let starts: Vec<usize> = (0..packets.len().saturating_sub(90))
            .filter(|&i| packets[i].slot == 0 && (0..90).all(|k| packets[i + k].slot as usize == k))
            .collect();
        assert!(!starts.is_empty(), "no complete turn in the recording");
        let mut csv = String::from("scan,variant,x,y,range\n");
        for n in 0..scans {
            let first = starts[n * (starts.len() - 1) / (scans.max(2) - 1)];
            let scan_pose = pose(packets[first].tick as i64);
            for (k, p) in packets[first..first + 90].iter().enumerate() {
                let spin = f64::from(p.speed_q6) / 64.0 * std::f64::consts::TAU / 60.0;
                let packet_pose = pose(p.tick as i64);
                for (i, sample) in p.samples.iter().enumerate() {
                    if !sample.valid() {
                        continue;
                    }
                    let bin = (4 * k + i) as u64;
                    let range = f64::from(sample.distance_mm) / 1000.0;
                    let sample_pose = pose(p.sim_sample_ticks[i]);
                    for variant in ["all", "packet_pose", "scan_pose", "no_sector", "no_lens", "none"] {
                        let at = match variant {
                            "packet_pose" => packet_pose,
                            "scan_pose" => scan_pose,
                            _ => sample_pose,
                        };
                        let (s, c) = at[2].sin_cos();
                        let axis = [at[0] + sensor.forward * c, at[1] + sensor.forward * s];
                        let skew = !matches!(variant, "no_sector" | "none");
                        let mut fit = sensor;
                        if !skew {
                            fit.sector_time = 0.0;
                        }
                        let angle = fit.beam_angle_at(at[2], bin, spin);
                        let lens = if matches!(variant, "no_lens" | "none") { [0.0; 2] } else { sensor.lens_offset(angle) };
                        let (dy, dx) = angle.sin_cos();
                        let o = [axis[0] + lens[0], axis[1] + lens[1]];
                        let _ = writeln!(csv, "{n},{variant},{},{},{range}", o[0] + range * dx, o[1] + range * dy);
                    }
                }
            }
        }
        std::fs::write(out, csv).unwrap();
    }
}
