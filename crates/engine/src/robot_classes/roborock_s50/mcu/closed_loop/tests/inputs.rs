// SPDX-License-Identifier: Apache-2.0
//! Changes of the body at the board's pins, each at its tick.
use super::*;

fn pending(bench: &McuHalf) -> (Vec<physics::Event>, Vec<physics::Event>) {
    let phy = bench.world.physics.as_ref().unwrap();
    let physics::Reply::Snapshot(snap) =
        phy.send(physics::Request::LidarFlushSnapshot(bench.ticks))
    else {
        panic!()
    };
    let body = bench.world.body.as_ref().unwrap();
    (body.pending.iter().copied().collect(), snap.pending)
}

#[test]
fn queued_inputs_apply_at_their_ticks_across_interval_ends() {
    const END: u64 = 800 * physics::SPAN;
    let mut whole = bench();
    run(&mut whole, END);
    let mut cut = bench();
    // Interval ends at arbitrary ticks, some inside spans, some on
    // queued ticks, a few of a single tick.
    let mut state = 0x9E37_79B9_7F4A_7C15_u64;
    let mut ends = 0;
    while cut.ticks < END {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        let length = match state % 4 {
            0 => 1,
            1 => state % 2_000,
            _ => state % 500_000,
        };
        let end = (cut.ticks + length.max(1)).min(END);
        run(&mut cut, end);
        let (queue, snapshot) = pending(&cut);
        assert_eq!(queue, snapshot, "at {}", cut.ticks);
        ends += 1;
    }
    let (w, c) = (whole.motion.as_ref().unwrap(), cut.motion.as_ref().unwrap());
    // Encoder edges as the bench logged them, at their own ticks.
    assert_eq!(whole.events, cut.events);
    assert_eq!((w.pulses, w.inputs.bumper()), (c.pulses, c.inputs.bumper()));
    let edges = whole
        .events
        .iter()
        .filter(|e| e[1] == 6 && e[2] == 1)
        .count() as u64;
    println!(
        "{ends} interval ends; {edges} left pulses, switches {:02b}",
        w.inputs.bumper()
    );
    assert!(edges > 100 && edges == w.pulses[0]);
    assert_eq!(w.inputs.bumper(), 0b11, "the robot reached the wall");
}

#[test]
fn a_restart_drops_the_queue_and_keeps_the_schedule() {
    let mut bench = bench();
    // Into the wall, then stop at an instant inside a span with
    // changes still queued.
    run(&mut bench, 700 * physics::SPAN);
    power(&bench.chip.mcu, 0.0);
    run(&mut bench, 760 * physics::SPAN + 12_345);
    let grid = |b: &McuHalf| b.world.body.as_ref().map(|b| (b.next, b.started)).unwrap();
    let before = grid(&bench);
    assert_eq!(bench.motion.as_ref().unwrap().inputs.bumper(), 0b11);
    bench.restart_motion();
    let (queue, snapshot) = pending(&bench);
    // Only the switches and the wall code, again, for the restarted board.
    let switch = |side| physics::Event {
        tick: bench.ticks,
        signal: physics::Signal::Bumper { side, closed: true },
    };
    let wall = physics::Event {
        tick: bench.ticks,
        signal: physics::Signal::Wall {
            level: 1023. / 4096.,
        },
    };
    assert_eq!(queue, [switch(0), switch(1), wall]);
    assert_eq!(snapshot, queue);
    let m = bench.motion.as_ref().unwrap();
    assert_eq!((grid(&bench), m.inputs.bumper()), (before, 0));
    run(&mut bench, 800 * physics::SPAN);
    assert_eq!(bench.motion.as_ref().unwrap().inputs.bumper(), 0b11);
}

/// One stop of the bench: its tick and the board's PD8 / PD10 pins as they
/// read after delivery.
struct Stop {
    tick: u64,
    pins: [bool; 2],
}

/// Run the bench as `run` does, stopping at every deadline, until
/// `until` holds or `end`; the bumper events seen in the queue (each
/// once, with the span it came from) and every stop.
fn watch(
    bench: &mut McuHalf,
    end: u64,
    until: impl Fn(&McuHalf) -> bool,
) -> (Vec<(u64, physics::Event)>, Vec<Stop>) {
    let mut events: Vec<(u64, physics::Event)> = Vec::new();
    let mut stops = Vec::new();
    while bench.ticks < end && !until(bench) {
        bench.advance_motion(true);
        let body = bench.world.body.as_ref().unwrap();
        let span = body.next.unwrap() - physics::SPAN;
        for e in &body.pending {
            if matches!(e.signal, physics::Signal::Bumper { .. })
                && !events.iter().any(|(_, seen)| seen == e)
            {
                events.push((span, *e));
            }
        }
        stops.push(Stop {
            tick: bench.ticks,
            pins: [
                bench.chip.mcu.gpio_read_input(3, 8),
                bench.chip.mcu.gpio_read_input(3, 10),
            ],
        });
        let deadline = bench.deadline(end);
        assert!(deadline > bench.ticks);
        bench.ticks = deadline;
    }
    (events, stops)
}

/// The pins at the last stop before `tick` and at the stop at `tick`.
fn pins_around(stops: &[Stop], tick: u64, side: usize) -> (bool, bool) {
    let at = stops
        .iter()
        .position(|s| s.tick == tick)
        .unwrap_or_else(|| panic!("no stop at {tick}"));
    assert!(at > 0);
    (stops[at - 1].pins[side], stops[at].pins[side])
}

/// A bumper press the physics produced reaches PD8 / PD10 at the tick it
/// is stamped with, inside the span it was computed for and not at the
/// span's boundary; backing away releases it the same way.
#[test]
fn a_bumper_contact_reaches_the_pins_at_its_stamped_tick() {
    const ODR: u32 = 0x4001_180c;
    let mut bench = bench();
    // Into the wall until both switches have closed.
    let (events, stops) = watch(&mut bench, 1200 * physics::SPAN, |b| {
        b.motion.as_ref().unwrap().inputs.bumper() == 0b11
    });
    assert_eq!(
        bench.motion.as_ref().unwrap().inputs.bumper(),
        0b11,
        "the robot reached the wall"
    );
    let mut pressed = [0u64; 2];
    for side in 0..2 {
        let presses: Vec<_> = events
            .iter()
            .filter(|(_, e)| matches!(e.signal, physics::Signal::Bumper { side: k, closed: true } if k == side))
            .collect();
        assert_eq!(presses.len(), 1, "side {side}: {events:?}");
        let &(span, event) = presses[0];
        // (a) Queued with a tick inside the span in which contact happened.
        assert!(
            event.tick > span && event.tick < span + physics::SPAN,
            "{event:?} in span {span}"
        );
        // (b) The pin is open at every stop before the tick, closed from it.
        let (before, at) = pins_around(&stops, event.tick, side);
        assert!(!before && at, "side {side}: {before} {at}");
        assert!(stops
            .iter()
            .filter(|s| s.tick < event.tick)
            .all(|s| !s.pins[side]));
        assert!(stops
            .iter()
            .filter(|s| s.tick >= event.tick)
            .all(|s| s.pins[side]));
        // Not at a span boundary: the tick lies strictly inside the span,
        // and the bench stopped there (it is a batch deadline).
        assert_ne!(event.tick % physics::SPAN, 0);
        pressed[side] = event.tick;
    }
    // (c) Back away: both wheels reverse. The releases arrive the same way.
    bench.chip.mcu.periph_write(ODR, 4, 0x10);
    assert_eq!(
        crate::robot_classes::roborock_s50::wiring::motors::read_drive(&bench.chip, &bench.pinout),
        [-0.6; 2]
    );
    let from = bench.ticks;
    let (events, stops) = watch(&mut bench, from + 1200 * physics::SPAN, |b| {
        b.motion.as_ref().unwrap().inputs.bumper() == 0
    });
    assert_eq!(
        bench.motion.as_ref().unwrap().inputs.bumper(),
        0,
        "the robot backed off the wall"
    );
    for side in 0..2 {
        let releases: Vec<_> = events
            .iter()
            .filter(|(_, e)| matches!(e.signal, physics::Signal::Bumper { side: k, closed: false } if k == side))
            .collect();
        assert_eq!(releases.len(), 1, "side {side}: {events:?}");
        let &(span, event) = releases[0];
        assert!(event.tick > pressed[side] && event.tick >= from);
        assert!(
            event.tick > span && event.tick < span + physics::SPAN,
            "{event:?} in span {span}"
        );
        let (before, at) = pins_around(&stops, event.tick, side);
        assert!(before && !at, "side {side}: {before} {at}");
        assert!(stops
            .iter()
            .filter(|s| s.tick < event.tick)
            .all(|s| s.pins[side]));
        assert!(stops
            .iter()
            .filter(|s| s.tick >= event.tick)
            .all(|s| !s.pins[side]));
    }
    println!("pressed at {pressed:?}");
}
