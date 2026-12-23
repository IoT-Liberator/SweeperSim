// SPDX-License-Identifier: Apache-2.0
//! S50 UART2 wire protocol, independent of the CPU and transport.
//! Each decoder follows one direction of one continuous UART stream.
#![forbid(unsafe_code)]

pub const VERSION_REQUEST: [u8; 6] = [0xaa, 0x02, 0x01, 0x80, 0x00, 0x2f];
const SYNC: u8 = 0xaa;
const ESC: u8 = 0xa9;
const MAX_PAYLOAD: usize = 128;

fn crc8(payload: &[u8]) -> u8 {
    let mut crc = 0;
    for &byte in payload {
        crc ^= byte;
        for _ in 0..8 {
            crc = (crc >> 1) ^ if crc & 1 == 1 { 0x8c } else { 0 };
        }
    }
    crc
}

/// Serialize normal S50 command TLVs with the same escaping as the RX path.
/// The supplied TLVs must fit in one normal frame.
pub fn encode(tlvs: &[u8]) -> Vec<u8> {
    let mut packet = vec![SYNC, tlvs.len() as u8, 0];
    for byte in tlvs.iter().copied().chain([crc8(tlvs)]) {
        match byte {
            ESC => packet.extend_from_slice(&[ESC, 0]),
            SYNC => packet.extend_from_slice(&[ESC, 1]),
            _ => packet.push(byte),
        }
    }
    packet[2] = (packet.len() - 3 - tlvs.len()) as u8;
    packet
}

/// Decoded TLV value in a normal frame. Length excludes the two-byte TL header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tlv<'a> {
    pub kind: u8,
    pub value: &'a [u8],
}

/// Either a validated sequence of TLVs or an F7–FA log (terminator only, no CRC).
pub struct Frame {
    body: Vec<u8>,
}

impl Frame {
    fn parse(length: usize, body: &[u8]) -> Option<Self> {
        if length > MAX_PAYLOAD || body.len() < 2 {
            return None;
        }
        if matches!(body[0], 0xf7..=0xfa) {
            return (body.len() <= MAX_PAYLOAD && body.last() == Some(&0x5e)).then(|| Self {
                body: body.to_vec(),
            });
        }

        // L counts unescaped TLV bytes. The surplus includes an escaped CRC if necessary.
        let mut bytes = body.iter().copied();
        let mut payload = Vec::with_capacity(length + 1);
        while let Some(byte) = bytes.next() {
            payload.push(match byte {
                ESC => match bytes.next()? {
                    0 => ESC,
                    1 => SYNC,
                    _ => return None,
                },
                _ => byte,
            });
        }
        let crc = payload.pop()?;
        if payload.len() != length || length < 2 || crc != crc8(&payload) {
            return None;
        }

        // Validate the entire frame before exposing any TLV, even a version reply.
        let mut rest = payload.as_slice();
        while !rest.is_empty() {
            rest = rest.get(2 + usize::from(*rest.get(1)?)..)?;
        }
        Some(Self { body: payload })
    }

    pub fn is_special(&self) -> bool {
        matches!(self.body[0], 0xf7..=0xfa)
    }

    /// The raw special record including its marker and terminator, if present.
    pub fn special(&self) -> Option<&[u8]> {
        self.is_special().then_some(&self.body)
    }

    pub fn tlvs(&self) -> impl Iterator<Item = Tlv<'_>> {
        let mut rest = if self.is_special() {
            &[][..]
        } else {
            &self.body
        };
        std::iter::from_fn(move || {
            let kind = *rest.first()?;
            let (value, next) = rest[2..].split_at(usize::from(rest[1]));
            rest = next;
            Some(Tlv { kind, value })
        })
    }
}

/// Incremental receiver. Discard its partial packet with `reset` at a known gap.
#[derive(Default)]
pub struct Decoder {
    wire: Vec<u8>,
}

impl Decoder {
    pub fn reset(&mut self) {
        self.wire.clear();
    }

    /// A literal AA always starts a new frame, even inside a truncated packet.
    pub fn push(&mut self, byte: u8) -> Option<Frame> {
        if byte == SYNC {
            self.reset();
        } else if self.wire.is_empty() {
            return None;
        }
        self.wire.push(byte);
        if self.wire.len() < 3 {
            return None;
        }
        let length = usize::from(self.wire[1]);
        if self.wire.len() != 3 + length + usize::from(self.wire[2]) {
            return None;
        }
        let frame = Frame::parse(length, &self.wire[3..]);
        self.reset();
        frame
    }
}

/// Iterate valid frames in one contiguous capture, skipping noise and partial ends.
pub fn frames(stream: &[u8]) -> impl Iterator<Item = Frame> + '_ {
    let mut decoder = Decoder::default();
    stream.iter().filter_map(move |&byte| decoder.push(byte))
}

/// Extract the first CRC-valid version value, which may share a frame with other TLVs.
pub fn version_reply(stream: &[u8]) -> Option<[u8; 64]> {
    frames(stream).find_map(|frame| {
        frame
            .tlvs()
            .find(|t| t.kind == 1 && t.value.len() == 64)?
            .value
            .try_into()
            .ok()
    })
}

/// Processed MCU report. The quaternion order follows the wire, and the wheel
/// order is intentionally left in the original two-channel convention.
#[derive(Debug, Clone, PartialEq)]
pub struct Tlv7 {
    /// Acceleration in m/s², including gravity.
    pub accel_xyz: [f32; 3],
    /// Angular velocity in rad/s.
    pub gyro_xyz: [f32; 3],
    pub quaternion_xyzw: [f32; 4],
    pub wheels: [i32; 2],
    pub filtered_mean_counts: f32,
    pub unknown_52: [u8; 4],
    /// Local MCU time when assembling the report, not SPI acquisition time.
    pub mcu_ms: u64,
}

impl Tlv7 {
    pub fn decode(value: &[u8]) -> Option<Self> {
        let data: &[u8; 64] = value.try_into().ok()?;
        let word = |at: usize| <[u8; 4]>::try_from(&data[at..at + 4]).unwrap();
        Some(Self {
            accel_xyz: std::array::from_fn(|i| f32::from_le_bytes(word(4 * i))),
            gyro_xyz: std::array::from_fn(|i| f32::from_le_bytes(word(12 + 4 * i))),
            quaternion_xyzw: std::array::from_fn(|i| f32::from_le_bytes(word(24 + 4 * i))),
            wheels: std::array::from_fn(|i| i32::from_le_bytes(word(40 + 4 * i))),
            filtered_mean_counts: f32::from_le_bytes(word(48)),
            unknown_52: word(52),
            mcu_ms: u64::from_le_bytes(data[56..].try_into().unwrap()),
        })
    }

    pub fn wheel_delta(&self, previous: &Self) -> [i32; 2] {
        std::array::from_fn(|i| self.wheels[i].wrapping_sub(previous.wheels[i]))
    }
}

#[derive(Debug, Default, PartialEq, Eq)]
pub struct Summary {
    pub normal_frames: usize,
    pub special_frames: usize,
    pub tlv7_reports: usize,
    /// Consecutive MCU reports whose source ticks differ by something other than 20 ms.
    pub off_grid_steps: usize,
}

/// Aggregate one continuous RX capture without logging any payload.
pub fn summarize(stream: &[u8]) -> Summary {
    let mut stats = Summary::default();
    let mut previous = None;
    for frame in frames(stream) {
        if frame.is_special() {
            stats.special_frames += 1;
            continue;
        }
        stats.normal_frames += 1;
        for report in frame
            .tlvs()
            .filter(|t| t.kind == 7)
            .filter_map(|t| Tlv7::decode(t.value))
        {
            if let Some(last) = previous {
                if report.mcu_ms.checked_sub(last) != Some(20) {
                    stats.off_grid_steps += 1;
                }
            }
            previous = Some(report.mcu_ms);
            stats.tlv7_reports += 1;
        }
    }
    stats
}
