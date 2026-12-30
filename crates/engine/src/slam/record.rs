// SPDX-License-Identifier: Apache-2.0
//! "slam-record v1": what the robot's Linux board receives (LDS packets and
//! the MCU's reports), with the true pose beside it for evaluation. The writers
//! and the parser in this module define the format.
//!
//! [`Recorder`] is fed by the S50's Linux half and only formats and
//! writes; it never feeds anything back into the run. [`read`] parses a
//! recording into typed records.

use sweepersim_error::{Context, Error};
use super::LDS_SLOTS;
use sweepersim_s50_serial_link::{Decoder, Tlv7};
use std::collections::{BTreeMap, VecDeque};
use crate::processor::allwinner_r16::AP_CLOCK;
use std::fmt::Write as _;
use std::io::Write;

pub const MAGIC: &str = "# slam-record v1";
/// An LDS packet on the wire.
pub const PACKET: usize = 22;
const SYNC: u8 = 0xfa;
const FIRST_SLOT: u8 = 0xa0;
/// MCU ticks per AP tick (72 MHz against 24 MHz).
const RATIO: i128 = AP_CLOCK.tick(1) as i128;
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

// ── Packet codec (the wire layout of `linux::lds::encode_lds`) ──────────

/// Decode a 22-byte packet's fields. Does not check the checksum.
pub fn decode_packet(raw: &[u8; PACKET], tick: u64, sim: [i64; 4]) -> Result<LdsPacket, Error> {
    if raw[0] != SYNC {
        return Err(Error::damaged(format!("packet starts with {:#04x}, not 0xfa", raw[0])));
    }
    let slot = raw[1].wrapping_sub(FIRST_SLOT);
    if slot >= LDS_SLOTS {
        return Err(Error::damaged(format!("packet index byte {:#04x} is outside 0xa0..=0xf9", raw[1])));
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

fn unhex(text: &str) -> Result<Vec<u8>, Error> {
    if text.len() % 2 != 0 || !text.is_ascii() {
        return Err(Error::damaged(format!("bad hex '{text}'")));
    }
    (0..text.len() / 2)
        .map(|i| u8::from_str_radix(&text[2 * i..2 * i + 2], 16).map_err(|_| Error::damaged(format!("bad hex '{text}'"))))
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

fn unescape(value: &str) -> Result<String, Error> {
    let bytes = value.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' {
            let h = value.get(i + 1..i + 3).ok_or_else(|| Error::damaged("truncated %-escape"))?;
            out.push(u8::from_str_radix(h, 16).map_err(|_| Error::damaged("bad %-escape"))?);
            i += 3;
        } else {
            out.push(bytes[i]);
            i += 1;
        }
    }
    String::from_utf8(out).map_err(|_| Error::damaged("escaped value is not UTF-8"))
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
    error: Option<std::io::Error>,
    pub counts: Counts,
}

impl<W: Write> Recorder<W> {
    pub fn new(mut out: W, header: &[Vec<(String, String)>]) -> Result<Self, Error> {
        out.write_all(format_header(header).as_bytes()).context("slam record")?;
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
                self.error = Some(e);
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
        let turn = crate::derived::wrap(pb[2] - pa[2]);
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
    pub fn finish(&mut self) -> Result<(), Error> {
        let c = self.counts;
        let footer = format!(
            "# end L={} M={} E={} T={} pose_late={} pose_missing={}",
            c.lds, c.motion, c.other, c.truth, c.pose_late, c.pose_missing
        );
        self.line(&footer);
        if let Some(e) = self.error.take() {
            return Err(e).context("slam record");
        }
        self.out.flush().context("slam record")
    }
}

// ── The robot model's numbers, for the header ───────────────────────

/// The `H` lines for a robot model and the scene file's base name.
/// Everything comes from the model's public data (`description::Robot`,
/// `lidar::Sensor`). The sector rule is
/// `Sensor::sector_step`; only its time constant is written.
pub fn header_for(robot: &crate::description::Robot, model: &str, scene: &str) -> Vec<Vec<(String, String)>> {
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
        ("lds_phase_rad", format!("{}", s.phase)),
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
        let per_count = |j: &crate::description::Joint, ticks: f64| {
            robot.model.links[j.child].collisions.iter().find_map(|c| match (c.name.as_str(), c.shape) {
                ("tyre", crate::description::Shape::Cylinder { radius, .. }) => Some(std::f64::consts::TAU * radius / ticks),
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
    fn next(&mut self, what: &str) -> Result<&'a str, Error> {
        self.it.next().ok_or_else(|| Error::damaged(format!("missing {what}")))
    }
    fn num<T: std::str::FromStr>(&mut self, what: &str) -> Result<T, Error> {
        let t = self.next(what)?;
        t.parse().map_err(|_| Error::damaged(format!("bad {what} '{t}'")))
    }
    fn word(&mut self, expect: &str) -> Result<(), Error> {
        let t = self.next(expect)?;
        if t == expect { Ok(()) } else { Err(Error::damaged(format!("expected '{expect}', found '{t}'"))) }
    }
    fn array<T: std::str::FromStr + Copy + Default, const N: usize>(&mut self, what: &str) -> Result<[T; N], Error> {
        let mut out = [T::default(); N];
        for v in &mut out {
            *v = self.num(what)?;
        }
        Ok(out)
    }
    fn end(&mut self) -> Result<(), Error> {
        match self.it.next() {
            None => Ok(()),
            Some(extra) => Err(Error::damaged(format!("unexpected extra field '{extra}'"))),
        }
    }
}

fn parse_lds(f: &mut Fields) -> Result<LdsPacket, Error> {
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
            return Err(Error::damaged("distance above 14 bits or flags above 3"));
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
    let raw: [u8; PACKET] = raw.try_into().map_err(|_| Error::damaged(format!("raw is not {PACKET} bytes")))?;
    let packet = LdsPacket { tick, slot, speed_q6, samples: samples.try_into().unwrap(), checksum, sim_sample_ticks, raw };
    // The slot first: a packet cannot hold one past the last.
    if slot >= LDS_SLOTS || encode_packet(&packet) != raw {
        return Err(Error::damaged("fields disagree with the raw bytes"));
    }
    Ok(packet)
}

fn parse_motion(f: &mut Fields) -> Result<MotionReport, Error> {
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
    let unknown_52: [u8; 4] = unk.try_into().map_err(|_| Error::damaged("unk52 is not 4 bytes"))?;
    Ok(MotionReport { tick, accel, gyro, quat_xyzw, wheels, filtered_mean_counts, mcu_ms, unknown_52 })
}

/// Parse a recording. Errors name the 1-based line.
pub fn read(text: &str) -> Result<Dataset, Error> {
    let mut set = Dataset::default();
    for (i, line) in text.lines().enumerate() {
        let at = |e: Error| Error::damaged(format!("line {}: {e}", i + 1));
        if i == 0 {
            if line != MAGIC {
                return Err(at(Error::damaged(format!("expected '{MAGIC}'"))));
            }
            continue;
        }
        if line.trim().is_empty() || line.starts_with('#') {
            continue;
        }
        let mut f = Fields { it: line.split_whitespace() };
        let kind = f.next("record type").map_err(at)?;
        let result: Result<(), Error> = (|| {
            match kind {
                "H" => {
                    for pair in f.it.by_ref() {
                        let (k, v) = pair.split_once('=').ok_or_else(|| Error::damaged(format!("'{pair}' is not key=value")))?;
                        if set.header.insert(k.to_string(), unescape(v)?).is_some() {
                            return Err(Error::damaged(format!("duplicate header key '{k}'")));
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
                other => return Err(Error::damaged(format!("unknown record type '{other}'"))),
            }
            Ok(())
        })();
        result.map_err(at)?;
    }
    if text.is_empty() {
        return Err(Error::damaged("line 1: empty file"));
    }
    Ok(set)
}

#[cfg(test)]
pub(crate) mod tests;
