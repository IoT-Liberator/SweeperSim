// SPDX-License-Identifier: Apache-2.0
//! The charging station's infrared codes: 129/130 inner left and right beams,
//! 132/136 outer. A bit is a low pulse, about 1 ms for 0 and 2.5 ms for 1.
use crate::io::IrEdge;

#[derive(Clone, Copy, Default)]
struct Rx {
    fell: u64,
    bits: u32,
    count: u32,
    heard: [u64; 4],
}

#[derive(Default)]
pub struct DockIr {
    rx: [Rx; 3],
}

impl DockIr {
    pub const fn new() -> Self {
        const RX: Rx = Rx { fell: 0, bits: 0, count: 0, heard: [0; 4] };
        DockIr { rx: [RX; 3] }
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
                if let Some(i) = [129, 130, 132, 136].iter().position(|&c| c == r.bits) {
                    r.heard[i] = e.t_us;
                }
            }
        }
    }
    /// How many receivers heard each code lately: left, right, far left, far right.
    pub fn heard(&self, now: u64) -> [u8; 4] {
        core::array::from_fn(|i| {
            self.rx.iter().filter(|r| r.heard[i] != 0 && now.saturating_sub(r.heard[i]) < 400_000).count() as u8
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
        assert_eq!(ir.heard(t), [1, 0, 0, 0]);
        assert_eq!(ir.heard(t + 1_000_000), [0; 4]);
    }
}
