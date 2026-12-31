// SPDX-License-Identifier: Apache-2.0
//! A read-only history of physics steps for the analyzer and the mechanics
//! view. A session has one ring, owned by its newest worker. A reader brings
//! its own cursor.
//!
//! The worker publishes once at the start of every 2.5 ms span, on the same
//! clock as truth and MCU_EVENTS. No reader registration, allocation, wait,
//! or feedback into the simulation. A reader looks at a fixed end point and
//! copies consecutive, individually sequence-locked rows. If the writer laps
//! it mid-copy it keeps the good prefix and resumes on its next call.

use std::sync::atomic::{fence, AtomicU32, AtomicU64, Ordering};

/// C ABI of one step, in native byte order, without pointers or padding.
/// Pairs are always [left, right]. Body axes are +X forward, +Y left, +Z up.
/// Rotations are right handed.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PhysicsV1 {
    /// Layout version 1 and sizeof(SweeperSimPhysicsV1), 232 bytes.
    pub abi: u32,
    pub size: u32,
    /// Worker identity and world reset count, as in SweeperSimTruthV1.
    pub run: u32,
    pub epoch: u32,
    /// From 1, continuous across resets. Time in 72 MHz MCU ticks.
    pub sequence: u64,
    pub ticks: u64,
    /// Radians, Rz(yaw) Ry(pitch) Rx(roll).
    pub roll: f64,
    pub pitch: f64,
    /// Body specific force at the axle reference (floor level), m/s².
    /// World velocity difference over the preceding step, plus +g world Z,
    /// resolved in the current body frame. First step uses gravity alone.
    pub accel: [f64; 3],
    /// Body angular velocity about its +Z axis, rad/s.
    pub yaw_rate: f64,
    /// Hub travel from SDF ride height, m, positive up into the chassis.
    pub suspension: [f64; 2],
    /// Spring compression including preload, q - SDF spring_reference, m.
    pub compression: [f64; 2],
    /// Drive angle about +Y (rad, whole turns included), angular speed
    /// (rad/s), rim speed (m/s), all positive forward, and support load (N).
    pub angle: [f64; 2],
    pub speed: [f64; 2],
    pub rim: [f64; 2],
    pub load: [f64; 2],
    /// Castor swivel about +Z and roller about fork +Y, rad, whole turns included.
    pub swivel: f64,
    pub roller: f64,
    /// Front shell along +X and scanner cap along +Z, m, both negative when pressed.
    pub bumper: f64,
    pub cap: f64,
    /// Scanner beam bearing relative to heading (rad CCW), and speed (rpm).
    pub head: f64,
    pub rpm: f64,
    /// Bits 0/1 scanner present/turning as in truth, 2/3 left/right slipping,
    /// 4 cap present, 5 roller present, 6 standalone bench, 7/8 main/side
    /// brush motor driven. Absent values are zero.
    pub flags: u32,
    /// The description's `sim:profile`: 1 roborock_s50, 2 roborock_s6_pure,
    /// 4 xiaomi_mijia_g1_mjstg1, 5 switchbot_k10_plus, 0 none.
    pub model: u32,
}

pub const SIZE: u32 = std::mem::size_of::<PhysicsV1>() as u32;
const _: () = assert!(SIZE == 232);
pub const CAPACITY: usize = 8192; // 20.48 seconds of virtual time.
/// The bits of [`PhysicsV1::flags`] beside the truth's scanner bits.
pub const SLIP_LEFT: u32 = 1 << 2;
pub const SLIP_RIGHT: u32 = 1 << 3;
pub const CAP: u32 = 1 << 4;
pub const ROLLER: u32 = 1 << 5;
pub const BENCH: u32 = 1 << 6;
pub const MAIN_BRUSH: u32 = 1 << 7;
pub const SIDE_BRUSH: u32 = 1 << 8;

const WORDS: usize = 29;
struct Slot {
    stamp: AtomicU64,
    data: [AtomicU64; WORDS],
}

impl Slot {
    const fn new() -> Self {
        Self {
            stamp: AtomicU64::new(0),
            data: [const { AtomicU64::new(0) }; WORDS],
        }
    }

    // One writer at a time, via History::publish. As in true_pose.rs, the
    // release/acquire fences catch interference even on weakly ordered CPUs.
    fn store(&self, row: PhysicsV1) {
        let stamp = self.stamp.load(Ordering::Relaxed);
        self.stamp.store(stamp + 1, Ordering::Relaxed);
        fence(Ordering::Release);
        // SAFETY: repr(C), exactly 6 u32, 2 u64 and 24 f64 in aligned groups.
        // Their sizes sum to 232. No padding, all bit patterns valid both ways.
        let words = unsafe { std::mem::transmute::<PhysicsV1, [u64; WORDS]>(row) };
        for (cell, word) in self.data.iter().zip(words) {
            cell.store(word, Ordering::Relaxed);
        }
        self.stamp.store(stamp + 2, Ordering::Release);
    }

    fn read(&self) -> Option<PhysicsV1> {
        let stamp = self.stamp.load(Ordering::Acquire);
        if stamp & 1 != 0 {
            return None;
        }
        let words = std::array::from_fn(|i| self.data[i].load(Ordering::Relaxed));
        fence(Ordering::Acquire);
        if self.stamp.load(Ordering::Relaxed) != stamp {
            return None;
        }
        // SAFETY: the inverse of store, after validating the sequence lock.
        Some(unsafe { std::mem::transmute::<[u64; WORDS], PhysicsV1>(words) })
    }
}

pub(crate) struct History<const N: usize = CAPACITY> {
    newest: AtomicU32,
    /// Even between publications, odd while a writer owns the ring.
    generation: AtomicU64,
    publisher: AtomicU32,
    first: AtomicU64,
    last: AtomicU64,
    /// Published steps in which a wheel slipped, over every run.
    slipped: AtomicU64,
    slots: Box<[Slot]>,
}

impl<const N: usize> Default for History<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> History<N> {
    pub(crate) fn new() -> Self {
        Self {
            newest: AtomicU32::new(0),
            generation: AtomicU64::new(0),
            publisher: AtomicU32::new(0),
            first: AtomicU64::new(0),
            last: AtomicU64::new(0),
            slipped: AtomicU64::new(0),
            slots: (0..N).map(|_| Slot::new()).collect(),
        }
    }

    /// Published steps in which a wheel slipped, also those no longer held.
    pub(crate) fn slipped(&self) -> u64 {
        self.slipped.load(Ordering::Relaxed)
    }

    /// Retire the old run immediately, even before the first sample.
    pub(crate) fn begin(&self, run: u32) {
        self.newest.fetch_max(run, Ordering::AcqRel);
    }

    fn claim(&self, generation: u64) -> bool {
        generation & 1 == 0
            && self
                .generation
                .compare_exchange(
                    generation,
                    generation + 1,
                    Ordering::Acquire,
                    Ordering::Relaxed,
                )
                .is_ok()
    }

    /// A collision can only be between overlapping workers, never a reader.
    /// As in true_pose.rs, skip instead of waiting. If a new run misses its first
    /// publications this way, the first available sequence counts the loss.
    pub(crate) fn publish(&self, row: PhysicsV1) {
        // Read the generation before checking ownership. A superseded
        // worker paused at the claim cannot acquire after a new publication
        // and make the new run miss an interior row.
        let generation = self.generation.load(Ordering::Acquire);
        if self.newest.load(Ordering::Acquire) != row.run || !self.claim(generation) {
            return;
        }
        if self.newest.load(Ordering::Acquire) == row.run {
            self.slots[row.sequence as usize % N].store(row);
            if crate::derived::Slip::slips(&row) {
                self.slipped.fetch_add(1, Ordering::Relaxed);
            }
            let fresh = self.publisher.load(Ordering::Relaxed) != row.run;
            if fresh {
                self.first.store(row.sequence, Ordering::Relaxed);
            }
            self.last.store(row.sequence, Ordering::Release);
            if fresh {
                self.publisher.store(row.run, Ordering::Release);
            }
        }
        self.generation
            .store(generation.wrapping_add(2), Ordering::Release);
    }

    /// Returns (rows copied, oldest rows lost since the supplied cursor).
    /// The caller advances only to the last row returned. No shared cursor.
    pub(crate) fn read(
        &self,
        run: u32,
        after: u64,
        capacity: usize,
        mut copy: impl FnMut(usize, PhysicsV1),
    ) -> (usize, u64) {
        let owner = self.newest.load(Ordering::Acquire);
        if owner == 0 || self.publisher.load(Ordering::Acquire) != owner {
            return (0, 0);
        }
        let end = self.last.load(Ordering::Acquire);
        let (start, dropped) = if after == u64::MAX {
            (end, 0)
        } else {
            let next = if run == owner { after + 1 } else { 1 };
            let oldest = self
                .first
                .load(Ordering::Relaxed)
                .max(end.saturating_sub(N as u64 - 1));
            (oldest.max(next), oldest.saturating_sub(next))
        };
        let mut count = 0;
        for sequence in (start..=end).take(capacity) {
            let Some(row) = self.slots[sequence as usize % N].read() else {
                break;
            };
            if row.run != owner || row.sequence != sequence {
                break;
            }
            copy(count, row);
            count += 1;
        }
        if count == 0 || self.newest.load(Ordering::Acquire) != owner {
            return (0, 0);
        }
        (count, dropped)
    }
}

#[cfg(test)]
mod tests;
