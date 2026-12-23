// SPDX-License-Identifier: Apache-2.0
//! An independent read-only history for the analyzer and the mechanics view.
//! The robot run and the command-driven desktop bench can coexist. Each has
//! one ring, owned by its newest worker. A reader brings its own cursor.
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
    /// Layout version 1 and sizeof(S50PhysicsV1), 232 bytes.
    pub abi: u32,
    pub size: u32,
    /// Worker identity and world reset count, as in S50TruthV1.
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
    /// 4 cap present, 5 roller present, 6 standalone bench. Absent values are zero.
    pub flags: u32,
    /// SDF name: 1 roborock_s50, 2 roborock_s6_pure, 3 switchbot_k10_plus,
    /// 4 xiaomi_mijia_g1_mjstg1, 0 other.
    pub model: u32,
}

pub const SIZE: u32 = std::mem::size_of::<PhysicsV1>() as u32;
const _: () = assert!(SIZE == 232);
pub const CAPACITY: usize = 8192; // 20.48 seconds of virtual time.
pub const BENCH: u32 = 1 << 6;

const WORDS: usize = 29;
struct Slot {
    stamp: AtomicU64,
    data: [AtomicU64; WORDS],
}

impl Slot {
    const fn new() -> Self {
        Self { stamp: AtomicU64::new(0), data: [const { AtomicU64::new(0) }; WORDS] }
    }

    // One writer at a time, via History::publish. As in truth.rs, the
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
    slots: [Slot; N],
}

pub(crate) static ROBOT_HISTORY: History = History::new();
pub(crate) static BENCH_HISTORY: History = History::new();

impl<const N: usize> History<N> {
    pub(crate) const fn new() -> Self {
        Self {
            newest: AtomicU32::new(0),
            generation: AtomicU64::new(0),
            publisher: AtomicU32::new(0),
            first: AtomicU64::new(0),
            last: AtomicU64::new(0),
            slots: [const { Slot::new() }; N],
        }
    }

    /// Retire the old run immediately, even before the first sample.
    pub(crate) fn begin(&self, run: u32) {
        self.newest.fetch_max(run, Ordering::AcqRel);
    }

    fn claim(&self, generation: u64) -> bool {
        generation & 1 == 0
            && self.generation.compare_exchange(generation, generation + 1, Ordering::Acquire, Ordering::Relaxed).is_ok()
    }

    /// A collision can only be between overlapping workers, never a reader.
    /// As in truth.rs, skip instead of waiting. If a new run misses its first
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
            let fresh = self.publisher.load(Ordering::Relaxed) != row.run;
            if fresh {
                self.first.store(row.sequence, Ordering::Relaxed);
            }
            self.last.store(row.sequence, Ordering::Release);
            if fresh {
                self.publisher.store(row.run, Ordering::Release);
            }
        }
        self.generation.store(generation.wrapping_add(2), Ordering::Release);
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
            let oldest = self.first.load(Ordering::Relaxed).max(end.saturating_sub(N as u64 - 1));
            (oldest.max(next), oldest.saturating_sub(next))
        };
        let mut count = 0;
        for sequence in (start..=end).take(capacity) {
            let Some(row) = self.slots[sequence as usize % N].read() else { break };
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
mod tests {
    use super::*;
    use std::{sync::Barrier, thread};

    fn sample(run: u32, sequence: u64) -> PhysicsV1 {
        let n = sequence as f64;
        PhysicsV1 {
            abi: 1,
            size: SIZE,
            run,
            epoch: sequence as u32 / 31,
            sequence,
            ticks: sequence * 180_000,
            roll: n,
            pitch: -n,
            accel: [n, -n, 2.0 * n],
            yaw_rate: 3.0 * n,
            suspension: [n, n + 1.0],
            compression: [n + 2.0, n + 3.0],
            angle: [n + 4.0, n + 5.0],
            speed: [n + 6.0, n + 7.0],
            rim: [n + 8.0, n + 9.0],
            load: [n + 10.0, n + 11.0],
            swivel: n + 12.0,
            roller: n + 13.0,
            bumper: n + 14.0,
            cap: n + 15.0,
            head: n + 16.0,
            rpm: n + 17.0,
            flags: sequence as u32 & 127,
            model: sequence as u32 % 5,
        }
    }

    fn drain<const N: usize>(h: &History<N>, run: u32, after: u64, limit: usize) -> (Vec<u64>, u64) {
        let mut rows = Vec::new();
        let (count, dropped) = h.read(run, after, limit, |i, t| {
            assert_eq!(i, rows.len());
            assert_eq!(t, sample(t.run, t.sequence));
            rows.push(t.sequence);
        });
        rows.truncate(count);
        (rows, dropped)
    }

    #[test]
    fn bounded_prefixes_drop_only_the_oldest_and_cursors_are_independent() {
        let h = History::<4>::new();
        assert_eq!(drain(&h, 0, 0, 4), (vec![], 0));
        h.begin(1);
        for n in 1..=10 {
            h.publish(sample(1, n));
        }
        assert_eq!(drain(&h, 0, 0, 2), (vec![7, 8], 6));
        assert_eq!(drain(&h, 1, 3, 5), (vec![7, 8, 9, 10], 3));
        assert_eq!(drain(&h, 1, 8, 2), (vec![9, 10], 0));
        assert_eq!(drain(&h, 1, 10, 4), (vec![], 0));
        assert_eq!(drain(&h, 0, u64::MAX, 4), (vec![10], 0));
        h.publish(sample(1, 11));
        assert_eq!(drain(&h, 1, 6, 4), (vec![8, 9, 10, 11], 1));
        assert_eq!(drain(&h, 1, 10, 4), (vec![11], 0));
    }

    #[test]
    fn newest_run_wins_and_a_busy_writer_never_blocks_a_new_one() {
        let h = History::<4>::new();
        h.begin(1);
        h.publish(sample(1, 1));
        h.begin(2);
        h.publish(sample(1, 2));
        assert_eq!(drain(&h, 1, 1, 4), (vec![], 0));
        h.generation.fetch_add(1, Ordering::Relaxed);
        h.publish(sample(2, 1));
        h.generation.fetch_add(1, Ordering::Release);
        h.publish(sample(2, 2));
        h.begin(1);
        h.publish(sample(1, 3));
        assert_eq!(drain(&h, 1, 20, 4), (vec![2], 1));
        // The retiring worker is suspended between checking ownership
        // and attempting its claim. The new worker publishes in between.
        let stale = h.generation.load(Ordering::Acquire);
        assert_eq!(h.newest.load(Ordering::Acquire), 2);
        // A run change in the middle invalidates the whole batch.
        assert_eq!(h.read(2, 1, 4, |_, _| h.begin(3)), (0, 0));
        h.publish(sample(3, 1));
        assert!(!h.claim(stale), "a stale writer could still claim the ring after the first row");
        h.publish(sample(3, 2));
        h.publish(sample(3, 3));
        assert_eq!(drain(&h, 3, 0, 4), (vec![1, 2, 3], 0));
    }

    #[test]
    fn multiple_readers_never_see_torn_repeated_or_reversed_rows() {
        const STEPS: u64 = 120_000;
        let h = History::<64>::new();
        h.begin(7);
        let start = Barrier::new(4);
        thread::scope(|scope| {
            for batch in [1, 9, 64] {
                scope.spawn({
                    let (h, start) = (&h, &start);
                    move || {
                        start.wait();
                        let mut cursor = 0;
                        while cursor < STEPS {
                            let (rows, lost) = drain(h, 7, cursor, batch);
                            cursor += lost;
                            for n in rows {
                                assert_eq!(n, cursor + 1);
                                cursor = n;
                            }
                        }
                    }
                });
            }
            start.wait();
            for n in 1..=STEPS {
                h.publish(sample(7, n));
            }
        });
    }
}
