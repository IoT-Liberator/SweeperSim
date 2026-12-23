// SPDX-License-Identifier: Apache-2.0
//! A read-only window on the simulation's true state, for a viewer.
//!
//! The physics worker (`s50-physics`) integrates the robot in steps of 2.5 ms
//! of virtual time. At the start of each step it publishes where the robot
//! is at that instant and where the scanner's turntable points, into one
//! process-wide slot. Any thread may read the latest snapshot at any time.
//!
//! The slot is a pure side channel:
//!
//! * nothing the simulation computes, writes or orders depends on it. The
//!   writer only stores numbers it already has; it never reads the slot's
//!   state back into the simulation and never waits;
//! * the reader never blocks the writer. It is a sequence lock built from
//!   atomics: the writer makes the counter odd, stores the words, makes it
//!   even again; a reader that saw an odd counter, or a counter that changed
//!   while it copied, discards the copy and tries again, a few times at most,
//!   then gives up for this call. A reader that is slow, stopped or absent
//!   costs the writer nothing;
//! * a writer that finds the slot busy (only possible while two runs
//!   overlap) skips that publication instead of waiting.
//!
//! The slot belongs to the newest physics worker created in the process:
//! an older one, still running, stops publishing when a newer one starts.
//! The coordinates are those of the scene (the same frame as the `POSE`
//! lines and the ray endpoints), not the physics world's own.

use std::sync::atomic::{fence, AtomicU32, AtomicU64, Ordering};

/// The snapshot as the C ABI has it (`s50_native_truth_v1`). Plain data:
/// fixed layout, no pointers, no padding. A reader sets `size` to
/// `sizeof(S50TruthV1)` (144) before the call.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TruthV1 {
    /// Layout version: 1. Set by the engine.
    pub abi: u32,
    /// `sizeof` this struct: 144. Set by the caller, checked by the engine.
    pub size: u32,
    /// Identifies the physics worker (one per run, from 1).
    pub run: u32,
    /// Counts the resets of that worker's simulated world; a change means
    /// the robot was put somewhere new and nothing should be blended.
    pub epoch: u32,
    /// Snapshots published by this worker so far, from 1. Rises by one per
    /// physics step; it stands still while the simulation does.
    pub sequence: u64,
    /// Virtual time of the snapshot, in 72 MHz board ticks.
    pub ticks: u64,
    /// Axle midpoint x and y in metres and heading in radians (not wrapped),
    /// in scene coordinates: the frame of the `POSE` lines.
    pub pose: [f64; 3],
    /// Height of the axle point above the scene's floor, metres, and the
    /// chassis roll and pitch, radians (rotation Rz(yaw) Ry(pitch) Rx(roll)).
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    /// The scanner turntable's axis, x and y in scene metres.
    pub scanner: [f64; 2],
    /// Bearing of the turntable's beam relative to the robot's heading,
    /// radians counterclockwise, between samples interpolated. The beam's
    /// scene bearing is `pose[2] + head`. Meaningful when `flags & 1`.
    pub head: f64,
    /// Turntable speed, revolutions per minute.
    pub rpm: f64,
    /// The head's position among the scanner's samples: 0 up to `bins`,
    /// fractions included. Sample n of a revolution is the beam at bin n.
    pub bin: f64,
    /// Height of the scanner's optical plane at the turntable axis, in the
    /// scene's own vertical frame (the mesh's map z): what the beams are cast
    /// at, tilt of the body included. Meaningful when `flags & 1`.
    pub scanner_z: f64,
    /// Map height of the floor the robot started on (world z = 0): `z` is
    /// measured from it; 0 for a grid scene.
    pub floor_z: f64,
    /// Bit 0: the scene has a scanner and `head`, `rpm` and `scanner` are
    /// valid. Bit 1: the turntable is turning.
    pub flags: u32,
    /// Samples per revolution.
    pub bins: u32,
}

pub const FLAG_HEAD: u32 = 1;
pub const FLAG_SPINNING: u32 = 2;
const ABI: u32 = 1;
pub const SIZE: u32 = std::mem::size_of::<TruthV1>() as u32;
const _: () = assert!(SIZE == 144);

const WORDS: usize = 17;

fn pack(t: &TruthV1) -> [u64; WORDS] {
    [
        u64::from(t.run) | u64::from(t.epoch) << 32,
        t.sequence,
        t.ticks,
        t.pose[0].to_bits(),
        t.pose[1].to_bits(),
        t.pose[2].to_bits(),
        t.z.to_bits(),
        t.roll.to_bits(),
        t.pitch.to_bits(),
        t.scanner[0].to_bits(),
        t.scanner[1].to_bits(),
        t.head.to_bits(),
        t.rpm.to_bits(),
        t.bin.to_bits(),
        t.scanner_z.to_bits(),
        t.floor_z.to_bits(),
        u64::from(t.flags) | u64::from(t.bins) << 32,
    ]
}

fn unpack(w: &[u64; WORDS]) -> TruthV1 {
    let f = |i: usize| f64::from_bits(w[i]);
    TruthV1 {
        abi: ABI,
        size: SIZE,
        run: w[0] as u32,
        epoch: (w[0] >> 32) as u32,
        sequence: w[1],
        ticks: w[2],
        pose: [f(3), f(4), f(5)],
        z: f(6),
        roll: f(7),
        pitch: f(8),
        scanner: [f(9), f(10)],
        head: f(11),
        rpm: f(12),
        bin: f(13),
        scanner_z: f(14),
        floor_z: f(15),
        flags: w[16] as u32,
        bins: (w[16] >> 32) as u32,
    }
}

/// One writer at a time, any number of readers, no waiting on either side.
#[derive(Debug)]
pub struct Slot {
    seq: AtomicU64,
    words: [AtomicU64; WORDS],
}

impl Slot {
    pub const fn new() -> Self {
        Self { seq: AtomicU64::new(0), words: [const { AtomicU64::new(0) }; WORDS] }
    }

    /// Store a snapshot. Returns false, having stored nothing, when another
    /// writer is inside the slot.
    pub fn publish(&self, t: &TruthV1) -> bool {
        let s = self.seq.load(Ordering::Relaxed);
        if s & 1 == 1
            || self.seq.compare_exchange(s, s + 1, Ordering::Relaxed, Ordering::Relaxed).is_err()
        {
            return false;
        }
        fence(Ordering::Release);
        for (cell, word) in self.words.iter().zip(pack(t)) {
            cell.store(word, Ordering::Relaxed);
        }
        self.seq.store(s + 2, Ordering::Release);
        true
    }

    /// The latest snapshot, or none when nothing was published yet, or the
    /// writer kept the slot busy through every attempt.
    pub fn read(&self) -> Option<TruthV1> {
        for _ in 0..8 {
            let before = self.seq.load(Ordering::Acquire);
            if before & 1 == 1 {
                std::hint::spin_loop();
                continue;
            }
            let mut copy = [0u64; WORDS];
            for (word, cell) in copy.iter_mut().zip(&self.words) {
                *word = cell.load(Ordering::Relaxed);
            }
            fence(Ordering::Acquire);
            if self.seq.load(Ordering::Relaxed) == before {
                let t = unpack(&copy);
                return (t.sequence > 0).then_some(t);
            }
        }
        None
    }
}

static SLOT: Slot = Slot::new();
static NEWEST: AtomicU32 = AtomicU32::new(0);

/// What the physics worker holds to publish: its run, its resets and how
/// many snapshots it has made.
#[derive(Debug)]
pub struct Writer {
    run: u32,
    epoch: u32,
    sequence: u64,
    slot: &'static Slot,
    newest: &'static AtomicU32,
}

/// The state to publish at one instant.
pub struct Frame {
    pub ticks: u64,
    pub pose: [f64; 3],
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    pub floor_z: f64,
    /// Scanner axis and the turntable, when the scene has a scanner.
    pub scanner: Option<Scanner>,
}

/// The scanner as published: its axis in the scene and its turntable.
#[derive(Clone, Copy, Debug)]
pub struct Scanner {
    pub at: [f64; 2],
    pub head: f64,
    pub rpm: f64,
    pub spinning: bool,
    pub bin: f64,
    pub bins: u32,
    pub z: f64,
}

impl Writer {
    /// A writer that publishes nothing (the worker of a test).
    pub const fn idle() -> Self {
        Self { run: 0, epoch: 0, sequence: 0, slot: &SLOT, newest: &NEWEST }
    }

    /// Become the process slot's owner: a new run. The slot is emptied.
    pub fn begin() -> Self {
        Self::begin_in(&SLOT, &NEWEST)
    }

    pub(crate) fn begin_in(slot: &'static Slot, newest: &'static AtomicU32) -> Self {
        let run = newest.fetch_add(1, Ordering::Relaxed).wrapping_add(1).max(1);
        newest.store(run, Ordering::Relaxed);
        slot.publish(&TruthV1 { run, ..TruthV1::default() });
        Self { run, epoch: 0, sequence: 0, slot, newest }
    }

    /// The history uses the same worker and world identifiers as this slot.
    pub(crate) fn identity(&self) -> (u32, u32) {
        (self.run, self.epoch)
    }

    pub fn is_idle(&self) -> bool {
        self.run == 0
    }

    /// The world was reset: the next snapshot is marked as a new epoch.
    pub fn restarted(&self) -> Self {
        Self { run: self.run, epoch: self.epoch.wrapping_add(1), sequence: self.sequence, slot: self.slot, newest: self.newest }
    }

    /// Return the producer's row even if another run now owns the UI slot.
    pub fn publish(&mut self, f: &Frame) -> TruthV1 {
        if self.run == 0 { return TruthV1::default(); }
        let valid = f.scanner.is_some();
        let s = f.scanner.unwrap_or(Scanner { at: [0.0; 2], head: 0.0, rpm: 0.0, spinning: false, bin: 0.0, bins: 0, z: 0.0 });
        self.sequence += 1;
        let row = TruthV1 {
            abi: ABI,
            size: SIZE,
            run: self.run,
            epoch: self.epoch,
            sequence: self.sequence,
            ticks: f.ticks,
            pose: f.pose,
            z: f.z,
            roll: f.roll,
            pitch: f.pitch,
            scanner: s.at,
            head: s.head,
            rpm: s.rpm,
            bin: s.bin,
            scanner_z: s.z,
            floor_z: f.floor_z,
            flags: u32::from(valid) * FLAG_HEAD | u32::from(s.spinning) * FLAG_SPINNING,
            bins: s.bins,
        };
        if self.newest.load(Ordering::Relaxed) == self.run {
            self.slot.publish(&row);
        }
        row
    }
}

/// The latest snapshot of the newest run in this process.
pub fn latest() -> Option<TruthV1> {
    SLOT.read()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicBool;
    use std::sync::Arc;
    use std::thread;
    use std::time::{Duration, Instant};

    /// A snapshot whose every field is a function of `n`, so that a torn
    /// copy (words of two snapshots) cannot satisfy `consistent`.
    fn of(n: u64) -> TruthV1 {
        let x = n as f64;
        TruthV1 {
            abi: ABI,
            size: SIZE,
            run: 7,
            epoch: (n % 5) as u32,
            sequence: n,
            ticks: n * 180_000,
            pose: [x, 2.0 * x, 3.0 * x],
            z: 4.0 * x,
            roll: 5.0 * x,
            pitch: 6.0 * x,
            scanner: [7.0 * x, 8.0 * x],
            head: 9.0 * x,
            rpm: 10.0 * x,
            bin: 11.0 * x,
            scanner_z: 12.0 * x,
            floor_z: 13.0 * x,
            flags: (n % 4) as u32,
            bins: (n % 1000) as u32,
        }
    }

    #[test]
    fn a_reader_never_sees_a_torn_or_reversed_snapshot() {
        let slot = Arc::new(Slot::new());
        assert_eq!(slot.read(), None);
        let stop = Arc::new(AtomicBool::new(false));
        let writer = {
            let (slot, stop) = (slot.clone(), stop.clone());
            thread::spawn(move || {
                let mut n = 1;
                while !stop.load(Ordering::Relaxed) {
                    assert!(slot.publish(&of(n)));
                    // Gaps of varying length, far shorter than the physics
                    // leaves: without any, readers on a machine with few
                    // cores may never find the slot at rest.
                    for _ in 0..n % 256 {
                        std::hint::spin_loop();
                    }
                    n += 1;
                }
                n - 1
            })
        };
        let readers: Vec<_> = (0..3)
            .map(|_| {
                let (slot, stop) = (slot.clone(), stop.clone());
                thread::spawn(move || {
                    let (mut last, mut seen, mut missed) = (0, 0u64, 0u64);
                    while !stop.load(Ordering::Relaxed) {
                        match slot.read() {
                            Some(t) => {
                                assert_eq!(t, of(t.sequence), "torn snapshot");
                                assert!(t.sequence >= last, "time went back: {} after {last}", t.sequence);
                                last = t.sequence;
                                seen += 1;
                            }
                            None => missed += 1,
                        }
                    }
                    (seen, missed, last)
                })
            })
            .collect();
        let began = Instant::now();
        while began.elapsed() < Duration::from_millis(1500) {
            thread::sleep(Duration::from_millis(20));
        }
        stop.store(true, Ordering::Relaxed);
        let written = writer.join().unwrap();
        assert!(written > 1000, "the writer made only {written} snapshots");
        for reader in readers {
            let (seen, _missed, last) = reader.join().unwrap();
            assert!(seen > 1000 && last <= written, "seen {seen}, last {last}, written {written}");
        }
        assert_eq!(slot.read(), Some(of(written)));
    }

    #[test]
    fn the_writer_skips_a_busy_slot_and_never_waits() {
        let slot = Slot::new();
        assert!(slot.publish(&of(1)));
        // A writer that stopped inside the slot leaves the counter odd.
        slot.seq.fetch_add(1, Ordering::Relaxed);
        assert!(!slot.publish(&of(2)));
        assert_eq!(slot.read(), None);
        slot.seq.fetch_add(1, Ordering::Relaxed);
        assert_eq!(slot.read(), Some(of(1)));
    }

    #[test]
    fn a_newer_run_takes_the_slot_and_an_older_one_stops_publishing() {
        let frame = |x: f64| Frame { ticks: 1, pose: [x, 0.0, 0.0], z: 0.0, roll: 0.0, pitch: 0.0, floor_z: 0.0, scanner: None };
        let slot: &'static Slot = Box::leak(Box::new(Slot::new()));
        let newest: &'static AtomicU32 = Box::leak(Box::new(AtomicU32::new(0)));
        let latest = || slot.read();
        let mut a = Writer::begin_in(slot, newest);
        a.publish(&frame(1.0));
        let first = latest().unwrap();
        assert_eq!((first.run, first.sequence, first.pose[0], first.flags), (a.run, 1, 1.0, 0));
        let mut b = Writer::begin_in(slot, newest);
        assert!(b.run > a.run);
        assert_eq!(latest(), None, "a new run starts with an empty slot");
        a.publish(&frame(2.0));
        assert_eq!(latest(), None, "the older run published after a newer one began");
        b.publish(&frame(3.0));
        assert_eq!(latest().unwrap().pose[0], 3.0);
        let mut c = b.restarted();
        c.publish(&frame(4.0));
        let t = latest().unwrap();
        assert_eq!((t.epoch, t.sequence), (1, 2));
        Writer::idle().publish(&frame(5.0));
        assert_eq!(latest().unwrap().pose[0], 4.0);
    }
}
