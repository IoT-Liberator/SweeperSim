// SPDX-License-Identifier: Apache-2.0
//! "slam-record v1": what the robot's Linux board receives (LDS packets and
//! the MCU's reports), with the true pose beside it for evaluation. The writers
//! and the parser in this module define the format.
//!
//! [`Recorder`] is fed by the S50's Linux half and only formats and
//! writes; it never feeds anything back into the run. [`read`] parses a
//! recording into typed records.

use std::collections::BTreeMap;

pub const MAGIC: &str = "# slam-record v1";
/// An LDS packet on the wire.
pub const PACKET: usize = 22;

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

mod header;
mod recorder;
mod text;
pub use header::*;
pub use recorder::*;
pub use text::*;

#[cfg(test)]
pub(crate) mod tests;
