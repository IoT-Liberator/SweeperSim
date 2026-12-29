// SPDX-License-Identifier: Apache-2.0
//! The charging station's infrared codes: 129/130 inner left and right beams,
//! 132/136 outer, unless the robot's station sends others. A bit is a low
//! pulse, short for 0 and long for 1. A receiver that sees several beams of
//! a station that sends them together gets their codes in one.
use crate::io::IrEdge;

#[derive(Clone, Copy, Default)]
struct Rx {
    fell: u64,
    bits: u32,
    count: u32,
    heard: [u64; 4],
}

pub struct DockIr {
    rx: [Rx; 3],
    /// The codes of the inner left and right beams and of the outer two.
    codes: [u32; 4],
}

impl Default for DockIr {
    fn default() -> Self {
        Self::new()
    }
}

impl DockIr {
    pub const fn new() -> Self {
        const RX: Rx = Rx { fell: 0, bits: 0, count: 0, heard: [0; 4] };
        DockIr { rx: [RX; 3], codes: [129, 130, 132, 136] }
    }

    /// For a station with other codes: inner left, inner right, outer left
    /// and outer right, left being that of a robot that faces the station.
    pub fn listen_for(&mut self, codes: [u8; 4]) {
        self.codes = codes.map(u32::from);
    }

    pub fn feed(&mut self, edges: &[IrEdge]) {
        for e in edges {
            let Some(r) = self.rx.get_mut(e.receiver as usize) else { continue };
            if e.level == 0 {
                if e.t_us.saturating_sub(r.fell) > 6_000 {
                    r.bits = 0;
                    r.count = 0;
                }
                r.fell = e.t_us;
                continue;
            }
            let one = e.t_us.saturating_sub(r.fell) > 1_750;
            r.bits = (r.bits << 1 | one as u32) & 0xff;
            r.count += 1;
            if r.count == 8 {
                // Every bit of a code: beams sent together add up.
                for (heard, code) in r.heard.iter_mut().zip(self.codes) {
                    if r.bits & code == code {
                        *heard = e.t_us;
                    }
                }
            }
        }
    }
    /// Which receivers heard each code lately, a bit for each receiver: left,
    /// right, far left, far right.
    pub fn heard(&self, now: u64) -> [u8; 4] {
        core::array::from_fn(|i| {
            let lately = |r: &Rx| r.heard[i] != 0 && now.saturating_sub(r.heard[i]) < 400_000;
            (0..3).filter(|&n| lately(&self.rx[n])).fold(0, |bits, n| bits | 1 << n)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_station_code_is_decoded_from_its_pulses() {
        let mut ir = DockIr::new();
        let mut t = 100_000u64;
        for bit in (0..8).rev() {
            let low = if 129 >> bit & 1 == 1 { 2_500 } else { 1_000 };
            for (at, level) in [(t, 0), (t + low, 1)] {
                ir.feed(&[IrEdge { t_us: at, receiver: 1, level }]);
            }
            t += 4_000;
        }
        assert_eq!(ir.heard(t), [2, 0, 0, 0]);
        assert_eq!(ir.heard(t + 1_000_000), [0; 4]);
    }

    /// Two beams of a station that sends its beams together, in one frame.
    #[test]
    fn beams_sent_together_are_both_heard() {
        let mut ir = DockIr::new();
        ir.listen_for([4, 2, 16, 8]);
        let mut t = 100_000u64;
        for bit in (0..8).rev() {
            let low = if 6 >> bit & 1 == 1 { 2_800 } else { 700 };
            for (at, level) in [(t, 0), (t + low, 1)] {
                ir.feed(&[IrEdge { t_us: at, receiver: 0, level }]);
            }
            t += 3_500;
        }
        assert_eq!(ir.heard(t), [1, 1, 0, 0]);
    }
}
