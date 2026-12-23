// SPDX-License-Identifier: Apache-2.0
//! A turning laser scanner with the packets of the Camsense X2, as the public
//! Camsense SDK (`SDK_V3.0`, `hclidar.cpp`) reads them: eight points each,
//! 400 a turn, on a serial line at 115200 baud.
//!
//! The module holds its motor at its speed by itself, so powering it is all the
//! board does; it turns at once.
//!
//! Unconfirmed: that the K10+ carries this module (the best candidate), and where
//! angle zero is and which way the angles run.

/// Turns a minute, nominal.
const RPM: f64 = 312.0;
const POINTS_PER_PACKET: u32 = 8;
const POINTS_PER_TURN: u32 = 400;
const STEP: f64 = 360.0 / POINTS_PER_TURN as f64;

#[derive(Default)]
pub struct CamsenseX2 {
    powered: bool,
    now: u64,
    /// Points swept since the last packet.
    swept: f64,
    /// The next packet's first point.
    next: u32,
}

impl CamsenseX2 {
    pub fn new() -> Self {
        Self::default()
    }

    /// The supply, from the time of the last [`CamsenseX2::advance`] on.
    pub fn set_power(&mut self, powered: bool) {
        self.powered = powered;
        if !powered {
            self.swept = 0.0;
            self.next = 0;
        }
    }

    /// The bytes sent up to `now`, in nanoseconds. `range` gives the distance
    /// in millimetres, up to 16383, at an angle in degrees.
    pub fn advance(&mut self, now: u64, mut range: impl FnMut(f64) -> Option<u16>) -> Vec<u8> {
        let seconds = now.saturating_sub(self.now) as f64 / 1e9;
        self.now = self.now.max(now);
        if self.powered {
            self.swept += RPM / 60.0 * f64::from(POINTS_PER_TURN) * seconds;
        }
        let mut bytes = Vec::new();
        while self.swept >= f64::from(POINTS_PER_PACKET) {
            self.swept -= f64::from(POINTS_PER_PACKET);
            bytes.extend(packet(self.next, &mut range));
            self.next = (self.next + POINTS_PER_PACKET) % POINTS_PER_TURN;
        }
        bytes
    }
}

/// Degrees as the packet holds them: 1/64 degree, from 0xA000.
fn angle(degrees: f64) -> [u8; 2] {
    (0xa000 + (degrees.rem_euclid(360.0) * 64.0).round() as u16).to_le_bytes()
}

fn packet(first: u32, range: &mut impl FnMut(f64) -> Option<u16>) -> Vec<u8> {
    let at = |point: u32| f64::from(point) * STEP;
    let mut bytes = vec![0x55, 0xaa, 0x03, POINTS_PER_PACKET as u8];
    bytes.extend(((RPM * 64.0) as u16).to_le_bytes());
    bytes.extend(angle(at(first)));
    for point in first..first + POINTS_PER_PACKET {
        // 14 bits of distance, bit 15 for none, then the signal's quality.
        match range(at(point)) {
            Some(mm) => bytes.extend([mm as u8, (mm >> 8) as u8 & 0x3f, 100]),
            None => bytes.extend([0, 0x80, 0]),
        }
    }
    bytes.extend(angle(at(first + POINTS_PER_PACKET - 1)));
    bytes.extend(checksum(&bytes).to_le_bytes());
    bytes
}

fn checksum(data: &[u8]) -> u16 {
    let sum = data.as_chunks::<2>().0.iter().fold(0u32, |sum, pair| {
        (sum << 1).wrapping_add(u32::from(u16::from_le_bytes(*pair)))
    });
    (((sum & 0x7fff) + (sum >> 15)) & 0x7fff) as u16
}
