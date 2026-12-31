// SPDX-License-Identifier: Apache-2.0
//! What the matcher is fed: lidar packets, motion reports and events, and the
//! scanner's turns assembled from the packets.

use super::*;

#[derive(Clone, Copy, Debug)]
pub struct Motion {
    pub wheels: [i32; 2],
    pub gyro_z: f64,
    pub mcu_ms: u64,
}

impl From<sweepersim_s50_serial_link::Tlv7> for Motion {
    fn from(report: sweepersim_s50_serial_link::Tlv7) -> Self {
        Self {
            wheels: report.wheels,
            gyro_z: report.gyro_xyz[2].into(),
            mcu_ms: report.mcu_ms,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Input<'a> {
    Lds(Packet),
    Motion(Motion),
    Event { kind: u8, payload: &'a [u8] },
    Bumper(bool),
}

#[derive(Clone, Copy)]
pub(super) struct TimedPacket {
    pub(super) tick: u64,
    pub(super) packet: Packet,
}

#[derive(Default)]
pub(super) struct Assembler {
    pub(super) packets: Vec<TimedPacket>,
    pub(super) last: Option<(TimedPacket, u64)>,
    pub(super) pending: VecDeque<Vec<TimedPacket>>,
}

impl Assembler {
    pub(super) fn close(&mut self) {
        if !self.packets.is_empty() {
            self.pending.push_back(std::mem::take(&mut self.packets));
        }
    }

    pub(super) fn push(&mut self, input: TimedPacket, period: u64, bounded_period: u64) -> bool {
        let slot = input.packet.slot;
        let mut wrapped = false;
        if let Some((last, last_period)) = self.last {
            let gap = input.tick - last.tick;
            if gap > bounded_period * 3 / 2 {
                self.packets.clear();
            } else {
                if gap == 0 {
                    return false;
                }
                let slots = i32::from(LDS_SLOTS);
                let advance = (i32::from(slot) - i32::from(last.packet.slot)).rem_euclid(slots);
                // Across missing slots the rate can change. Bound the phase
                // advance by the two endpoint rates, not just the newest one.
                let elapsed = |p: u64| gap as f64 * f64::from(slots) / p as f64;
                let lo = elapsed(period.max(last_period));
                let hi = elapsed(period.min(last_period));
                let steps = [advance, advance + slots]
                    .into_iter()
                    .filter(|&n| n > 0 && (lo - 3.0..=hi + 3.0).contains(&f64::from(n)))
                    .min_by(|&a, &b| {
                        let mid = (lo + hi) / 2.0;
                        (f64::from(a) - mid)
                            .abs()
                            .total_cmp(&(f64::from(b) - mid).abs())
                    });
                match steps {
                    Some(steps) => {
                        wrapped = i32::from(last.packet.slot) + steps >= slots;
                        if wrapped {
                            self.close();
                        }
                    }
                    None if lo > 3.0 => {
                        // The old phase can no longer explain the stream.
                        // Discard the partial turn and anchor on this packet.
                        self.packets.clear();
                    }
                    None => return false,
                }
            }
        }
        self.last = Some((input, period));
        if slot == 0 || wrapped || !self.packets.is_empty() {
            self.packets.push(input);
            if slot == LDS_SLOTS - 1 {
                self.close();
            }
            true
        } else {
            false
        }
    }
}
