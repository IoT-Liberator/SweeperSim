// SPDX-License-Identifier: Apache-2.0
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
                            assert!(
                                t.sequence >= last,
                                "time went back: {} after {last}",
                                t.sequence
                            );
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
        assert!(
            seen > 1000 && last <= written,
            "seen {seen}, last {last}, written {written}"
        );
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
    let frame = |x: f64| Frame {
        ticks: 1,
        pose: [x, 0.0, 0.0],
        z: 0.0,
        roll: 0.0,
        pitch: 0.0,
        floor_z: 0.0,
        scanner: None,
    };
    let slot = Arc::new(Slot::new());
    let latest = || slot.read();
    let mut a = Writer::begin(slot.clone());
    a.publish(&frame(1.0));
    let first = latest().unwrap();
    assert_eq!(
        (first.run, first.sequence, first.pose[0], first.flags),
        (a.run, 1, 1.0, 0)
    );
    let mut b = Writer::begin(slot.clone());
    assert!(b.run > a.run);
    assert_eq!(latest(), None, "a new run starts with an empty slot");
    a.publish(&frame(2.0));
    assert_eq!(
        latest(),
        None,
        "the older run published after a newer one began"
    );
    b.publish(&frame(3.0));
    assert_eq!(latest().unwrap().pose[0], 3.0);
    Writer::idle().publish(&frame(5.0));
    assert_eq!(latest().unwrap().pose[0], 3.0);
}

#[test]
fn a_new_run_hides_old_truth_even_where_it_could_not_empty_the_slot() {
    let frame = Frame {
        ticks: 1,
        pose: [1.0, 0.0, 0.0],
        z: 0.0,
        roll: 0.0,
        pitch: 0.0,
        floor_z: 0.0,
        scanner: None,
    };
    let slot = Arc::new(Slot::new());
    Writer::begin(slot.clone()).publish(&frame);
    assert!(slot.read().is_some());
    // A writer is inside the slot while the next run begins.
    slot.seq.fetch_add(1, Ordering::Relaxed);
    let _next = Writer::begin(slot.clone());
    slot.seq.fetch_add(1, Ordering::Relaxed);
    assert_eq!(slot.read(), None);
}
