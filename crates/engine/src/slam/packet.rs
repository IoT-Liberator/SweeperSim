// SPDX-License-Identifier: Apache-2.0
//! The S50 scanner's 22-byte packet: what the board's Linux side receives,
//! the recorder writes down and the matcher is fed. All of it, encoding and
//! decoding, is here.

use super::LDS_SLOTS;

/// A packet's length on the wire.
pub const PACKET: usize = 22;
pub(super) const SYNC: u8 = 0xfa;
const FIRST_SLOT: u8 = 0xa0;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sample {
    /// Low 14 bits of the distance word, mm from the lens.
    pub distance_mm: u16,
    pub strength: u16,
    /// The two top bits of the distance word: bit 1 = invalid (bit 15),
    /// bit 0 = strength warning (bit 14).
    pub flags: u8,
}

impl Sample {
    pub fn valid(&self) -> bool {
        self.flags & 2 == 0 && self.distance_mm > 0
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Packet {
    /// Byte 1 less 0xA0: the packet holds bins `4 * slot` to `4 * slot + 3`.
    pub slot: u8,
    /// Turntable speed in 1/64 rpm.
    pub speed_q6: u16,
    pub samples: [Sample; 4],
}

/// The check word that the first twenty bytes give.
pub(crate) fn checksum(raw: &[u8; PACKET]) -> u16 {
    let sum = raw[..20].chunks_exact(2).fold(0u32, |sum, word| {
        2 * sum + u32::from(u16::from_le_bytes([word[0], word[1]]))
    });
    (((sum & 32767) + (sum >> 15)) & 32767) as u16
}

impl Packet {
    /// The fields of `raw` and the check word it carries, neither the header
    /// nor the sum judged: a slot past the last is left for the caller.
    pub(super) fn unpack(raw: &[u8; PACKET]) -> (Self, u16) {
        let word = |at: usize| u16::from_le_bytes([raw[at], raw[at + 1]]);
        let samples = std::array::from_fn(|i| {
            let distance = word(4 + 4 * i);
            Sample {
                distance_mm: distance & 0x3fff,
                strength: word(6 + 4 * i),
                flags: (distance >> 14) as u8,
            }
        });
        let packet = Self {
            slot: raw[1].wrapping_sub(FIRST_SLOT),
            speed_q6: word(2),
            samples,
        };
        (packet, word(20))
    }

    /// The bytes with `check` as the check word, right or not.
    pub(super) fn pack(&self, check: u16) -> [u8; PACKET] {
        let mut raw = [0; PACKET];
        raw[0] = SYNC;
        raw[1] = FIRST_SLOT + self.slot;
        raw[2..4].copy_from_slice(&self.speed_q6.to_le_bytes());
        for (i, sample) in self.samples.iter().enumerate() {
            let at = 4 + 4 * i;
            let distance = (sample.distance_mm & 0x3fff) | (u16::from(sample.flags & 3) << 14);
            raw[at..at + 2].copy_from_slice(&distance.to_le_bytes());
            raw[at + 2..at + 4].copy_from_slice(&sample.strength.to_le_bytes());
        }
        raw[20..].copy_from_slice(&check.to_le_bytes());
        raw
    }

    /// The bytes on the wire.
    pub(crate) fn encode(&self) -> [u8; PACKET] {
        let check = checksum(&self.pack(0));
        self.pack(check)
    }

    /// Decode an AP packet independently of the recording format.
    pub fn decode(raw: &[u8; PACKET]) -> Result<Self, &'static str> {
        let (packet, check) = Self::unpack(raw);
        if raw[0] != SYNC || packet.slot >= LDS_SLOTS {
            return Err("invalid LDS header");
        }
        if checksum(raw) != check {
            return Err("invalid LDS checksum");
        }
        Ok(packet)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_packet_comes_back_from_its_bytes() {
        let samples = [(1234, 120, 0), (32, 0, 2), (16383, 7, 1), (0, 0, 2)].map(
            |(distance_mm, strength, flags)| Sample {
                distance_mm,
                strength,
                flags,
            },
        );
        let raw = Packet {
            slot: 89,
            speed_q6: 19200,
            samples,
        }
        .encode();
        let back = Packet::decode(&raw).unwrap();
        assert_eq!(
            (back.slot, back.speed_q6, back.samples),
            (89, 19200, samples)
        );
        let mut spoiled = raw;
        spoiled[20] ^= 1;
        assert_eq!(
            Packet::decode(&spoiled).unwrap_err(),
            "invalid LDS checksum"
        );
    }
}
