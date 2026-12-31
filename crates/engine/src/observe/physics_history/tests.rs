// SPDX-License-Identifier: Apache-2.0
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
    assert!(
        !h.claim(stale),
        "a stale writer could still claim the ring after the first row"
    );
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
