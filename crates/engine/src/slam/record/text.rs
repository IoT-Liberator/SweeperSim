// SPDX-License-Identifier: Apache-2.0
//! The text of a recording: each record's line, and the reader.

use super::*;
use crate::slam::{packet::SYNC, Packet, LDS_SLOTS};
use std::fmt::Write as _;
use sweepersim_error::Error;

// ── Packets ─────────────────────────────────────────────────────────

/// Decode a 22-byte packet's fields. Does not check the checksum.
pub fn decode_packet(raw: &[u8; PACKET], tick: u64, sim: [i64; 4]) -> Result<LdsPacket, Error> {
    if raw[0] != SYNC {
        return Err(Error::damaged(format!(
            "packet starts with {:#04x}, not 0xfa",
            raw[0]
        )));
    }
    let (packet, checksum) = Packet::unpack(raw);
    if packet.slot >= LDS_SLOTS {
        return Err(Error::damaged(format!(
            "packet index byte {:#04x} is outside 0xa0..=0xf9",
            raw[1]
        )));
    }
    let Packet {
        slot,
        speed_q6,
        samples,
    } = packet;
    Ok(LdsPacket {
        tick,
        slot,
        speed_q6,
        samples,
        checksum,
        sim_sample_ticks: sim,
        raw: *raw,
    })
}

pub(super) fn encode_packet(p: &LdsPacket) -> [u8; PACKET] {
    Packet {
        slot: p.slot,
        speed_q6: p.speed_q6,
        samples: p.samples,
    }
    .pack(p.checksum)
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
        .map(|i| {
            u8::from_str_radix(&text[2 * i..2 * i + 2], 16)
                .map_err(|_| Error::damaged(format!("bad hex '{text}'")))
        })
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
            let h = value
                .get(i + 1..i + 3)
                .ok_or_else(|| Error::damaged("truncated %-escape"))?;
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
    let _ = write!(
        s,
        " check {} sim_sample_ticks {a} {b} {c} {d} raw {}",
        p.checksum,
        hex(&p.raw)
    );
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

// ── Reader ──────────────────────────────────────────────────────────

struct Fields<'a> {
    it: std::str::SplitWhitespace<'a>,
}

impl<'a> Fields<'a> {
    fn next(&mut self, what: &str) -> Result<&'a str, Error> {
        self.it
            .next()
            .ok_or_else(|| Error::damaged(format!("missing {what}")))
    }
    fn num<T: std::str::FromStr>(&mut self, what: &str) -> Result<T, Error> {
        let t = self.next(what)?;
        t.parse()
            .map_err(|_| Error::damaged(format!("bad {what} '{t}'")))
    }
    fn word(&mut self, expect: &str) -> Result<(), Error> {
        let t = self.next(expect)?;
        if t == expect {
            Ok(())
        } else {
            Err(Error::damaged(format!("expected '{expect}', found '{t}'")))
        }
    }
    fn array<T: std::str::FromStr + Copy + Default, const N: usize>(
        &mut self,
        what: &str,
    ) -> Result<[T; N], Error> {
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
        samples.push(LdsSample {
            distance_mm,
            strength,
            flags,
        });
    }
    f.word("check")?;
    let checksum = f.num("checksum")?;
    f.word("sim_sample_ticks")?;
    let sim_sample_ticks = f.array("sample tick")?;
    f.word("raw")?;
    let raw = unhex(f.next("raw hex")?)?;
    f.end()?;
    let raw: [u8; PACKET] = raw
        .try_into()
        .map_err(|_| Error::damaged(format!("raw is not {PACKET} bytes")))?;
    let packet = LdsPacket {
        tick,
        slot,
        speed_q6,
        samples: samples.try_into().unwrap(),
        checksum,
        sim_sample_ticks,
        raw,
    };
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
    let unknown_52: [u8; 4] = unk
        .try_into()
        .map_err(|_| Error::damaged("unk52 is not 4 bytes"))?;
    Ok(MotionReport {
        tick,
        accel,
        gyro,
        quat_xyzw,
        wheels,
        filtered_mean_counts,
        mcu_ms,
        unknown_52,
    })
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
        let mut f = Fields {
            it: line.split_whitespace(),
        };
        let kind = f.next("record type").map_err(at)?;
        let result: Result<(), Error> = (|| {
            match kind {
                "H" => {
                    for pair in f.it.by_ref() {
                        let (k, v) = pair
                            .split_once('=')
                            .ok_or_else(|| Error::damaged(format!("'{pair}' is not key=value")))?;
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
                    set.records.push(Record::Tlv(OtherTlv {
                        tick,
                        kind,
                        payload,
                    }));
                }
                "T" => {
                    let tick = f.num("tick")?;
                    let [x_m, y_m, yaw_rad] = f.array("pose")?;
                    f.end()?;
                    set.records.push(Record::Truth(Truth {
                        tick,
                        x_m,
                        y_m,
                        yaw_rad,
                    }));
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
