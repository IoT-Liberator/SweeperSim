// SPDX-License-Identifier: Apache-2.0
//! Latest robot-run inputs and outputs, independent of stdout and pin tracing.
//! The physics worker starts the row at the same instant as truth. The MCU
//! thread finishes it after applying the events due at that tick, including
//! a coincident DRDY. No extra physics requests, SPI reads or IMU samples.
//! The separate desktop bench never claims or writes this slot.

use std::sync::atomic::{fence, AtomicU32, AtomicU64, Ordering};

/// The robot's live values as plain data, native byte order. Pairs are L/R,
/// triples X/Y/Z, cliff ranks front L/R then side L/R. An absent field's
/// zero storage is not a measurement; consult flags before interpreting it.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RobotLiveV1 {
    pub abi: u32,
    pub size: u32,
    /// Same worker, world and physics step as the robot's physics history.
    pub run: u32,
    pub epoch: u32,
    pub sequence: u64,
    /// MCU input time, in 72 MHz board ticks.
    pub ticks: u64,
    /// Physics truth at the step boundary: axle forward m/s and body +Z rad/s.
    pub velocity: [f64; 2],
    /// Signed tyre rim m/s (+ forward), then signed electrical PWM fractions.
    pub rim: [f64; 2],
    pub duty: [f64; 2],
    /// Cumulative rising edges actually delivered, independent of direction.
    pub pulses: [u64; 2],
    /// Inward front shell travel (mm), scene x/y (m) and yaw (rad), scanner rpm.
    pub travel_mm: f64,
    pub pose: [f64; 3],
    pub rpm: f64,
    /// Bits 0/1: scanner present/turning as in truth. See constants below.
    pub flags: u32,
    /// Closed switches and missing floor respectively, one bit per side/rank.
    pub bumper: u32,
    pub cliff: u32,
    /// Latest wall-phase code (held between selections), actual cliff pin codes.
    pub wall: u32,
    pub cliff_adc: [u16; 4],
    /// Latest Bosch register words, in SPI order, and sample rate in Hz.
    pub raw_gyro: [i16; 3],
    pub raw_accel: [i16; 3],
    pub imu_hz: u32,
    /// Distinct LiDAR bearings acquired since the last stop, up to one sweep.
    pub rays: u64,
}

pub const HAS_WALL: u32 = 1 << 2;
pub const WALL_VALID: u32 = 1 << 3;
pub const IMU_VALID: u32 = 1 << 4;
pub const WALL_SELECTED: u32 = 1 << 5;
pub const CLIFF_ADC: u32 = 1 << 6;
pub const SIL: u32 = 1 << 7;
/// Bits 8..11: each fitted cliff rank, independent of the current return.
pub const FIRST_CLIFF: u32 = 1 << 8;
/// Bit 12 distinguishes darkness from an absent dock model. The spare
/// nibbles at bits 16, 20 and 24 carry instantaneous sector visibility,
/// left / top / right. The older v1 reader ignores unknown flag bits.
pub const HAS_DOCK_IR: u32 = 1 << 12;

/// Bits 13..15 and 28..29 use reserved space. SIL rows have no station power
/// observations; never infer them from IR.
pub const HAS_DOCK_POWER: u32 = 1 << 13;
pub const DOCK_SEATED: u32 = 1 << 14;
pub const DOCK_PILOT: u32 = 1 << 15;
pub const DOCK_RATED: u32 = 1 << 28;
pub const CELL_CHARGING: u32 = 1 << 29;

/// The dock's receivers and contacts are simulated
/// and no station stands in the scene, which is not the same as no model.
pub const NO_STATION: u32 = 1 << 30;

pub(crate) fn dock_power_flags(seated: bool, pilot: bool, rated: bool, cell_a: f64) -> u32 {
    HAS_DOCK_POWER
        | if seated { DOCK_SEATED } else { 0 }
        | if pilot { DOCK_PILOT } else { 0 }
        | if rated { DOCK_RATED } else { 0 }
        | if cell_a > 0. { CELL_CHARGING } else { 0 }
}

pub(crate) fn dock_flags([l, t, r]: [u8; 3]) -> u32 {
    HAS_DOCK_IR | u32::from(l & 15) << 16 | u32::from(t & 15) << 20 | u32::from(r & 15) << 24
}

pub const SIZE: u32 = std::mem::size_of::<RobotLiveV1>() as u32;
const _: () = assert!(SIZE == 184);
const WORDS: usize = 23;

/// A sequence lock like truth's. All payload accesses are atomic, even a
/// copy discarded after a collision. A new run immediately hides old data.
#[derive(Default)]
pub(crate) struct Slot {
    owner: AtomicU32,
    stamp: AtomicU64,
    data: [AtomicU64; WORDS],
}

impl Slot {
    pub(crate) fn begin(&self, run: u32) {
        self.owner.fetch_max(run, Ordering::AcqRel);
    }

    pub(crate) fn publish(&self, row: RobotLiveV1) {
        let stamp = self.stamp.load(Ordering::Acquire);
        if stamp & 1 != 0
            || self.owner.load(Ordering::Acquire) != row.run
            || self
                .stamp
                .compare_exchange(stamp, stamp + 1, Ordering::Acquire, Ordering::Relaxed)
                .is_err()
        {
            return;
        }
        // A retiring worker cannot replace a row from the next run: the
        // claim above would have failed if that worker published meanwhile.
        fence(Ordering::Release);
        // SAFETY: repr(C), 9 u32, 5 u64, 11 f64 and 10 16-bit integers.
        // These occupy exactly 184 bytes, with no padding or invalid bits.
        let words = unsafe { std::mem::transmute::<RobotLiveV1, [u64; WORDS]>(row) };
        for (cell, word) in self.data.iter().zip(words) {
            cell.store(word, Ordering::Relaxed);
        }
        self.stamp.store(stamp + 2, Ordering::Release);
    }

    pub(crate) fn read(&self) -> Option<RobotLiveV1> {
        // Match truth's bounded read. No reader ever takes the writer's lock.
        for _ in 0..8 {
            let stamp = self.stamp.load(Ordering::Acquire);
            if stamp & 1 != 0 {
                std::hint::spin_loop();
                continue;
            }
            let words = std::array::from_fn(|i| self.data[i].load(Ordering::Relaxed));
            fence(Ordering::Acquire);
            if self.stamp.load(Ordering::Relaxed) == stamp {
                // SAFETY: inverse of publish, after checking the sequence lock.
                let row = unsafe { std::mem::transmute::<[u64; WORDS], RobotLiveV1>(words) };
                return (row.sequence != 0 && row.run == self.owner.load(Ordering::Acquire))
                    .then_some(row);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{sync::Barrier, thread};

    #[test]
    fn robot_live_positive_cell_current_is_independent_of_contact_and_power() {
        let steady = HAS_DOCK_POWER | DOCK_SEATED | DOCK_RATED;
        for amps in [-0.5, 0.] {
            assert_eq!(dock_power_flags(true, false, true, amps), steady);
        }
        assert_eq!(
            dock_power_flags(true, false, true, 0.5),
            steady | CELL_CHARGING
        );
    }

    fn sample(run: u32, n: u64) -> RobotLiveV1 {
        let x = n as f64;
        RobotLiveV1 {
            abi: 1,
            size: SIZE,
            run,
            epoch: (n / 97) as u32,
            sequence: n,
            ticks: n * 180_000,
            velocity: [-x, x],
            rim: [2. * x, -x],
            duty: [0.25, -0.5],
            pulses: [n, n * 7],
            travel_mm: x,
            pose: [x, x * 2., x * 3.],
            rpm: 300. + x,
            flags: n as u32,
            bumper: (n & 3) as u32,
            cliff: (n & 15) as u32,
            wall: n as u32,
            cliff_adc: [n as u16; 4],
            raw_gyro: [n as i16; 3],
            raw_accel: [-(n as i32) as i16; 3],
            imu_hz: 100,
            rays: n % 361,
        }
    }

    #[test]
    fn layout_and_generation_are_stable_even_across_overlapping_workers() {
        use std::mem::offset_of;
        assert_eq!(offset_of!(RobotLiveV1, velocity), 32);
        assert_eq!(offset_of!(RobotLiveV1, pulses), 80);
        assert_eq!(offset_of!(RobotLiveV1, pose), 104);
        assert_eq!(offset_of!(RobotLiveV1, flags), 136);
        assert_eq!(offset_of!(RobotLiveV1, cliff_adc), 152);
        assert_eq!(offset_of!(RobotLiveV1, raw_gyro), 160);
        assert_eq!(offset_of!(RobotLiveV1, imu_hz), 172);
        assert_eq!(offset_of!(RobotLiveV1, rays), 176);
        let slot = Slot::default();
        assert_eq!(slot.read(), None);
        slot.begin(1);
        slot.publish(sample(1, 1));
        assert_eq!(slot.read(), Some(sample(1, 1)));
        slot.begin(2);
        assert_eq!(slot.read(), None);
        slot.begin(1);
        slot.publish(sample(1, 2));
        assert_eq!(slot.read(), None);
        slot.stamp.fetch_add(1, Ordering::Relaxed);
        slot.publish(sample(2, 1));
        assert_eq!(slot.read(), None);
        slot.stamp.fetch_add(1, Ordering::Release);
        slot.publish(sample(2, 2));
        slot.publish(sample(1, 3));
        assert_eq!(slot.read(), Some(sample(2, 2)));
    }

    #[test]
    fn concurrent_readers_see_only_complete_ordered_samples() {
        const STEPS: u64 = 50_000;
        let slot = Slot::default();
        slot.begin(7);
        let start = Barrier::new(4);
        thread::scope(|scope| {
            for _ in 0..3 {
                scope.spawn(|| {
                    start.wait();
                    let mut last = 0;
                    while last < STEPS {
                        if let Some(row) = slot.read() {
                            assert!(row.sequence >= last);
                            assert_eq!(row, sample(7, row.sequence));
                            last = row.sequence;
                        }
                    }
                });
            }
            start.wait();
            for n in 1..=STEPS {
                slot.publish(sample(7, n));
            }
        });
    }
}
