// SPDX-License-Identifier: Apache-2.0
//! The S50 laser scanner's serial packets, as the simulator sends them: 22
//! bytes `FA`, `A0 + slot`, speed in 1/64 rpm, four returns of distance and
//! strength, checksum. A slot is four of the 360 bearings.

/// Bearing of bin 0 and the direction of the sweep, the simulator's S50
/// convention: `angle = -98.4 deg - bin * 1 deg`, zero straight ahead,
/// positive to the left.
const PHASE_DEGREES: f64 = 98.4;

/// One return: the bearing's bin, how far, and the bearing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ray {
    pub bin: u32,
    /// 0 without a return.
    pub metres: f64,
    /// Radians from straight ahead, positive to the left.
    pub angle: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Packet {
    /// 0 to 89.
    pub slot: u8,
    pub rpm: f64,
    /// Millimetres; `None` without a return.
    pub distance_mm: [Option<u16>; 4],
}

impl Packet {
    pub fn rays(&self) -> [Ray; 4] {
        core::array::from_fn(|i| {
            let bin = u32::from(self.slot) * 4 + i as u32;
            Ray {
                bin,
                metres: self.distance_mm[i].map_or(0.0, |mm| f64::from(mm) / 1000.0),
                angle: (-PHASE_DEGREES - f64::from(bin)).to_radians(),
            }
        })
    }
}

pub fn checksum(body: &[u8]) -> u16 {
    let sum = body.chunks_exact(2).fold(0u32, |sum, word| {
        2 * sum + u32::from(u16::from_le_bytes([word[0], word[1]]))
    });
    (((sum & 0x7fff) + (sum >> 15)) & 0x7fff) as u16
}

/// Finds packets in a byte stream; bytes that do not form one are dropped.
#[derive(Default)]
pub struct Parser {
    data: [u8; 22],
    len: usize,
    pub bad_checksums: u64,
}

impl Parser {
    pub fn push(&mut self, byte: u8) -> Option<Packet> {
        let fits = match self.len {
            0 => byte == 0xfa,
            1 => (0xa0..=0xf9).contains(&byte),
            _ => true,
        };
        if !fits {
            self.len = usize::from(byte == 0xfa);
            self.data[0] = byte;
            return None;
        }
        self.data[self.len] = byte;
        self.len += 1;
        if self.len < 22 {
            return None;
        }
        self.len = 0;
        let word = |at: usize| u16::from_le_bytes([self.data[at], self.data[at + 1]]);
        if checksum(&self.data[..20]) != word(20) {
            self.bad_checksums += 1;
            return None;
        }
        Some(Packet {
            slot: self.data[1] - 0xa0,
            rpm: f64::from(word(2)) / 64.0,
            distance_mm: core::array::from_fn(|i| {
                let value = word(4 + 4 * i);
                // Bit 15 marks an invalid sample.
                (value & 0x8000 == 0 && value != 0).then_some(value & 0x3fff)
            }),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_packet_survives_noise_and_a_bad_one_is_counted() {
        let mut good = [0u8; 22];
        good[..8].copy_from_slice(&[0xfa, 0xa1, 0x00, 0x4b, 0xe8, 0x03, 120, 0]);
        good[9] = 0x80;
        let check = checksum(&good[..20]);
        good[20..].copy_from_slice(&check.to_le_bytes());
        let mut bad = good;
        bad[4] ^= 1;
        let mut parser = Parser::default();
        let stream: Vec<u8> = [0x11, 0xfa, 0x00]
            .iter()
            .chain(&bad)
            .chain(&good)
            .copied()
            .collect();
        let packets: Vec<Packet> = stream.into_iter().filter_map(|b| parser.push(b)).collect();
        assert_eq!(parser.bad_checksums, 1);
        assert_eq!(
            packets,
            [Packet {
                slot: 1,
                rpm: 300.0,
                distance_mm: [Some(1000), None, None, None]
            }]
        );
        assert_eq!(packets[0].rays()[0].bin, 4);
    }
}
