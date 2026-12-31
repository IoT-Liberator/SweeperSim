// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::session::Removable;

/// Both wheels forward at half duty, everything else off.
struct Forward;

impl Outputs for Forward {
    fn wheels(&self) -> [f64; 2] {
        [0.5; 2]
    }
    fn wheels_powered(&self) -> bool {
        true
    }
    fn cleaning(&self) -> [f64; 3] {
        [0.; 3]
    }
    fn fan_powered(&self) -> bool {
        false
    }
    fn charger(&self) -> (ChargeLimits, bool) {
        Default::default()
    }
}

/// A second of driving without a chip: the body moves and its encoders say so.
#[test]
fn a_world_runs_alone() {
    let mut world = World::new(crate::description::s50().clone());
    world.start(0, &Forward);
    let (mut now, mut edges) = (0, 0);
    while now < crate::tick::PER_SECOND {
        edges += world
            .step(now, &Forward)
            .iter()
            .filter(|c| matches!(c, Change::Encoder { .. }))
            .count();
        now = world.next_event();
    }
    let Reply::Snapshot(snap) = world.physics.as_ref().unwrap().send(Request::Snapshot) else {
        panic!()
    };
    assert!(snap.pose[0] > 0.05, "{:?}", snap.pose);
    assert!(edges > 10, "{edges}");
}

/// Fan and brushes on, wheels still.
struct Sweeping;

impl Outputs for Sweeping {
    fn wheels(&self) -> [f64; 2] {
        [0.; 2]
    }
    fn wheels_powered(&self) -> bool {
        false
    }
    fn cleaning(&self) -> [f64; 3] {
        [0.6, 0., 0.]
    }
    fn fan_powered(&self) -> bool {
        true
    }
    fn charger(&self) -> (ChargeLimits, bool) {
        Default::default()
    }
}

/// Step `world` until `end`, only where it asks to be stepped or, with
/// `every`, also that often; what changed, with its tick.
fn run(world: &mut World, out: &dyn Outputs, end: u64, every: Option<u64>) -> Vec<(u64, Change)> {
    let mut seen = Vec::new();
    let mut now = world.next_event();
    while now < end {
        seen.extend(world.step(now, out).into_iter().map(|change| (now, change)));
        let next = world.next_event();
        assert!(next > now, "nothing left to do at {now}, yet asked again");
        now = every.map_or(next, |every| next.min(now + every));
    }
    seen
}

/// An owner that follows `next_event` alone, as one without a chip's batches
/// does, sees everything, on time.
#[test]
fn next_event_names_everything_the_world_has_to_do() {
    let mut world = World::new(crate::description::s50().clone());
    world.start(0, &Sweeping);
    assert_eq!(
        world.next_event(),
        0,
        "a body that starts has its first span to take"
    );
    world.press_key(0, 0, 101);
    let seen = run(&mut world, &Sweeping, crate::tick::PER_SECOND, None);
    let released = seen
        .iter()
        .find(|(_, c)| matches!(c, Change::Contact(_)))
        .map(|(at, _)| *at);
    assert_eq!(released, Some(101 * crate::tick::PER_MS));
    let edges = |seen: &[(u64, Change)]| {
        seen.iter()
            .filter(|(_, c)| matches!(c, Change::Tach(_)))
            .count()
    };
    let mut often = World::new(crate::description::s50().clone());
    often.start(0, &Sweeping);
    let all = edges(&run(
        &mut often,
        &Sweeping,
        crate::tick::PER_SECOND,
        Some(128),
    ));
    assert!(
        all > 2000 && edges(&seen) == all,
        "{} of {all} tachometer edges",
        edges(&seen)
    );
}

/// A key held by a body at rest is let go on time too.
#[test]
fn a_press_ends_at_rest() {
    let mut world = World::new(crate::description::s50().clone());
    world.press_key(2, 5, 20);
    assert_eq!(world.next_event(), 5 + 20 * crate::tick::PER_MS);
}

/// A 4 x 3 m walled room, the robot in its middle.
fn enter(world: &mut World, now: u64, out: &dyn Outputs) -> Readings {
    let wall = "#".repeat(80);
    let grid = wall.clone() + &format!("#{}#", ".".repeat(78)).repeat(58) + &wall;
    let ground = Default::default();
    let room = Room {
        width: 80,
        height: 60,
        cell: 0.05,
        at: [2., 1.5, 0.],
        grid: &grid,
        edge: None,
        ground: &ground,
    };
    let room = world.survey(now, &room).unwrap();
    world.enter(now, room, out)
}

/// A turntable told to stand stands also in the next room.
#[test]
fn the_scanner_keeps_its_turntable_in_a_new_room() {
    let still = lidar::Table {
        driven: false,
        rpm: 0.,
        start: None,
    };
    let mut world = World::new(crate::description::s50().clone());
    world.start(0, &Forward);
    world.turn_scanner(0, still);
    enter(&mut world, 0, &Forward);
    world.step(0, &Forward);
    assert_eq!(world.observe(crate::tick::PER_MS * 500).2.len(), 0);
}

/// The restarted electronics' inputs are at rest: a bin that is out and a cap
/// that is held are reported again.
#[test]
fn a_restart_reports_the_switches_that_stand() {
    use crate::sensors::switches_and_keys::{Contact, ContactState as State};
    let mut world = World::new(crate::description::s50().clone());
    world.start(0, &Forward);
    world.fit(0, Removable::DustBin, false, &Forward);
    world.press_cap(0, 1000);
    let seen = world.rewired(72, &Forward);
    for contact in [Contact::Part(Removable::DustBin), Contact::Cap] {
        assert!(
            seen.contains(&Change::Contact(State {
                contact,
                asserted: true
            })),
            "{contact:?}: {seen:?}"
        );
    }
}

/// Within one tick: what the body does, in its order, then the receivers,
/// then the timed presses end.
#[test]
fn one_tick_reports_in_order() {
    use crate::{
        physics::{Event, Signal},
        sensors::switches_and_keys::{Contact, ContactState as State},
    };
    let mut world = World::new(crate::description::s50().clone());
    world.power_on(0, &Forward);
    world.start(0, &Forward);
    world.step(0, &Forward);
    let at = 1000;
    world.press_key(1, 0, 0);
    let body = world.body.as_mut().unwrap();
    // Queued out of order; ticks sort them, and one tick keeps arrival order.
    body.queue([
        Event {
            tick: at,
            signal: Signal::Bumper {
                side: 0,
                closed: true,
            },
        },
        Event {
            tick: at,
            signal: Signal::Part {
                part: Removable::DustBin,
                fitted: false,
            },
        },
        Event {
            tick: at,
            signal: Signal::Floor {
                sensor: 0,
                missing: true,
            },
        },
    ]);
    world.switches.release_at = None;
    let seen = world.step(at, &Forward);
    let contact = |contact, asserted| Change::Contact(State { contact, asserted });
    assert_eq!(
        seen,
        [
            Change::Bumper {
                side: 0,
                closed: true
            },
            contact(Contact::Part(Removable::DustBin), true),
            Change::Floor {
                sensor: 0,
                missing: true
            },
            contact(Contact::Key(1), false),
        ]
    );
}

/// What was computed ahead for one room's station does not happen in the next.
#[test]
fn a_new_room_drops_the_old_stations_events() {
    let mut world = World::new(crate::description::s50().clone());
    world.power_on(0, &Forward);
    world.start(0, &Forward);
    world.step(0, &Forward);
    let dock = crate::physics::Signal::Dock {
        seated: true,
        masks: [0; 3],
    };
    world.body.as_mut().unwrap().queue([crate::physics::Event {
        tick: 1000,
        signal: dock,
    }]);
    enter(&mut world, 72, &Forward);
    world.step(1000, &Forward);
    assert!(!world.charging.as_ref().unwrap().seated);
}

/// Wheels powered at `0`, the fan on: what a library drives.
struct Duty(f64);

impl Outputs for Duty {
    fn wheels(&self) -> [f64; 2] {
        [self.0; 2]
    }
    fn wheels_powered(&self) -> bool {
        true
    }
    fn cleaning(&self) -> [f64; 3] {
        [0.6, 0., 0.]
    }
    fn fan_powered(&self) -> bool {
        true
    }
    fn charger(&self) -> (ChargeLimits, bool) {
        Default::default()
    }
}

/// The same duties, changing every millisecond, move a body stepped at fixed
/// times as far as one stopped wherever it asks; its tachometer pulses and its
/// presses end too.
#[test]
fn one_body_has_one_rule() {
    const MS: u64 = crate::tick::PER_MS;
    // On for the second millisecond of every five: the newest value at a
    // 2.5 ms boundary would be zero at every other one.
    let duty = |ms: u64| if ms % 5 == 1 { 0.9 } else { 0. };
    let edges = |changes: &mut dyn Iterator<Item = Change>| {
        changes.filter(|c| matches!(c, Change::Tach(_))).count()
    };

    let mut watched = World::new(crate::description::s50().clone());
    watched.start(0, &Duty(0.));
    let mut pulses = 0;
    for ms in 0..1000 {
        let out = Duty(duty(ms));
        let mut now = ms * MS;
        while now < (ms + 1) * MS {
            pulses += edges(&mut watched.step(now, &out).into_iter());
            now = watched.next_event().max(now + 1);
        }
    }

    let mut stepped = World::new(crate::description::s50().clone());
    let wall = "#".repeat(80);
    let grid = wall.clone() + &format!("#{}#", ".".repeat(78)).repeat(58) + &wall;
    let ground = Default::default();
    let room = Room {
        width: 80,
        height: 60,
        cell: 0.05,
        at: [1., 1.5, 0.],
        grid: &grid,
        edge: None,
        ground: &ground,
    };
    let room = stepped.survey(0, &room).unwrap();
    stepped.open(room, None, false, &Duty(0.));
    stepped.press_key(0, 0, 5);
    let (mut heard, mut released) = (0, None);
    for ms in 0..1000 {
        let out = Duty(duty(ms));
        let end = (ms + 1) * MS;
        let boundary = (ms * MS + 1).next_multiple_of(crate::physics::SPAN);
        for now in Some(boundary).filter(|&b| b < end).into_iter().chain([end]) {
            let changes = stepped.tick(now, &out, now == end).1;
            released = released.or(changes
                .iter()
                .find(|(_, c)| matches!(c, Change::Contact(_)))
                .map(|(at, _)| *at));
            heard += edges(&mut changes.into_iter().map(|(_, c)| c));
        }
    }
    let a = watched.snapshot(1000 * MS).pose[0];
    assert_eq!(released, Some(5 * MS));
    // A stepped body takes its first span with the motors off.
    assert!(
        pulses > 1000 && heard.abs_diff(pulses) < 40,
        "{heard} and {pulses} tachometer edges"
    );
    let Reply::Snapshot(snap) = stepped.physics.as_ref().unwrap().send(Request::Snapshot) else {
        panic!()
    };
    let b = snap.pose[0];
    assert!(
        a > 0.008 && (a - b).abs() < 0.001,
        "watched {a} m, stepped {b} m"
    );
}

/// At one tick the body's changes come first, then what the receivers make of
/// the station as it now stands.
#[test]
fn receivers_follow_the_changes_queued_for_their_tick() {
    use crate::physics::{Event, Signal};
    let mut world = World::new(crate::description::s50().clone());
    world.power_on(0, &Forward);
    world.start(0, &Forward);
    let ground = crate::dock::fixture([1., 1.5, 0.]);
    let grid = ".".repeat(3600);
    let at = [1.232, 1.5, std::f64::consts::PI];
    let room = Room {
        width: 60,
        height: 60,
        cell: 0.05,
        at,
        grid: &grid,
        edge: None,
        ground: &ground,
    };
    let room = world.survey(0, &room).unwrap();
    world.enter(0, room, &Forward);
    // Step up to the receivers' next look at the light.
    let pulse = loop {
        let now = world.next_event();
        if world.charging.as_ref().unwrap().ir.next == Some(now)
            && world.body.as_ref().unwrap().next > Some(now)
        {
            break now;
        }
        world.step(now, &Forward);
    };
    let lit = Signal::DockIr { masks: [0x0f; 3] };
    let pressed = Signal::Bumper {
        side: 0,
        closed: true,
    };
    world
        .body
        .as_mut()
        .unwrap()
        .pending
        .retain(|e| e.tick != pulse);
    world.body.as_mut().unwrap().queue([
        Event {
            tick: pulse,
            signal: lit,
        },
        Event {
            tick: pulse,
            signal: pressed,
        },
    ]);
    let seen = world.step(pulse, &Forward);
    let bumper = seen
        .iter()
        .position(|c| matches!(c, Change::Bumper { .. }))
        .expect("the queued change");
    let receiver = seen
        .iter()
        .position(|c| matches!(c, Change::Receiver { .. }))
        .expect("a lit receiver");
    assert!(bumper < receiver, "{seen:?}");
}

/// Standing still with the main and the side brush driven as given.
struct Brushing([f64; 2]);

impl Outputs for Brushing {
    fn wheels(&self) -> [f64; 2] {
        [0.; 2]
    }
    fn wheels_powered(&self) -> bool {
        false
    }
    fn cleaning(&self) -> [f64; 3] {
        [0., self.0[0], self.0[1]]
    }
    fn fan_powered(&self) -> bool {
        false
    }
    fn charger(&self) -> (ChargeLimits, bool) {
        Default::default()
    }
}

/// The floor marks a view makes of half a second of a body driven by `out`:
/// for each mark whether it joins the one before.
fn swept(out: &dyn Outputs) -> (Vec<u32>, [bool; 2]) {
    const END: u64 = crate::tick::PER_SECOND / 2;
    let readouts = Arc::new(Readouts::default());
    let mut world = World::new(crate::description::s50().clone());
    world.publish_to(readouts.clone());
    world.start(0, out);
    run(&mut world, out, END, None);
    let mut view = crate::view::View::default();
    let mut rows = Vec::new();
    readouts.history.read(0, 0, 1000, |_, step| {
        rows.push(crate::host::PhysicsRow::from(step))
    });
    assert!(rows.len() > 100, "{} steps", rows.len());
    view.push_rows(&rows);
    for row in rows.iter().step_by(8) {
        view.observe(row.ns as f64 / 1e9, 0., 0., 0., [0.; 3]);
    }
    let marks = view.sweeps(END, 0, 0).1;
    let moved = [
        |m: &crate::view::Sweep| m.a,
        |m: &crate::view::Sweep| m.tips[0],
    ]
    .map(|of| marks.windows(2).any(|pair| of(&pair[0]) != of(&pair[1])));
    (marks.iter().map(|m| m.join).collect(), moved)
}

#[test]
fn driven_brushes_mark_the_floor() {
    let (joins, [_, tip_turned]) = swept(&Brushing([0.6, 0.6]));
    use crate::view::{JOIN_MAIN, JOIN_SIDE};
    assert!(joins.len() > 10 && tip_turned, "{joins:?}");
    assert!(
        joins[1..].iter().all(|&join| join == JOIN_MAIN | JOIN_SIDE),
        "{joins:?}"
    );
    for (drive, bit) in [([0.6, 0.], JOIN_MAIN), ([0., -0.6], JOIN_SIDE)] {
        let (joins, [_, tip_turned]) = swept(&Brushing(drive));
        assert!(
            joins.len() > 10 && joins[1..].iter().all(|&join| join == bit),
            "{drive:?}: {joins:?}"
        );
        assert_eq!(tip_turned, bit == JOIN_SIDE, "{drive:?}");
    }
    assert!(swept(&Brushing([0., 0.])).0.is_empty());
}

/// A viewer's row says what drives the wheels at its tick, also where the span
/// that starts there is driven with the mean of the one before.
#[test]
fn a_row_shows_the_command_at_its_tick_not_the_span_s_mean() {
    let mut world = World::new(crate::description::s50().clone());
    world.publish_to(Default::default());
    world.start(0, &Duty(0.2));
    for (at, duty) in [
        (0, 0.2),
        (crate::tick::PER_MS, 0.2),
        (2 * crate::tick::PER_MS, 0.8),
    ] {
        world.tick(at, &Duty(duty), true);
    }
    let (reply, _) = world.tick(crate::physics::SPAN, &Duty(0.8), true);
    assert_eq!(reply.live.expect("a row at the boundary").duty, [0.8; 2]);
}

/// Both wheels at what the test last said.
struct Told(std::cell::Cell<f64>);

impl Outputs for Told {
    fn wheels(&self) -> [f64; 2] {
        [self.0.get(); 2]
    }
    fn wheels_powered(&self) -> bool {
        true
    }
    fn cleaning(&self) -> [f64; 3] {
        [0.; 3]
    }
    fn fan_powered(&self) -> bool {
        false
    }
    fn charger(&self) -> (ChargeLimits, bool) {
        Default::default()
    }
}

/// The duty of each span, by its start.
#[derive(Clone, Default)]
struct Spans(Arc<std::sync::Mutex<Vec<(u64, f64)>>>);

impl SpanWatch for Spans {
    fn boundary(&mut self, _: u64, _: u32, _: [f64; 2]) {}
    fn span(&mut self, now: u64, duty: [f64; 2], _: [f64; 3], _: Option<f64>) {
        self.0.lock().unwrap().push((now, duty[0]));
    }
}

/// The physics is given a span's duty before the span begins, so that it
/// computes while the processor runs: what is written after that is the next
/// span's.
#[test]
fn a_duty_written_in_the_last_eighth_millisecond_is_the_next_span_s() {
    let out = Told(0.5.into());
    let spans = Spans::default();
    let mut world = World::new(crate::description::s50().clone());
    world.start(0, &out);
    world.body.as_mut().unwrap().watch = Some(Box::new(spans.clone()));
    let boundary = 4 * crate::physics::SPAN;
    let written = boundary - crate::tick::PER_MS / 8;
    let mut now = 0;
    while now <= boundary + crate::physics::SPAN {
        if now == written {
            out.0.set(-0.5);
        }
        world.step(now, &out);
        let next = world.next_event();
        now = if now < written {
            next.min(written)
        } else {
            next
        };
    }
    let spans = spans.0.lock().unwrap();
    let duty = |at| spans.iter().find(|s| s.0 == at).unwrap().1;
    assert_eq!(duty(boundary), 0.5);
    assert!(duty(boundary + crate::physics::SPAN) < 0.0, "{spans:?}");
}

/// Backing and driving against a station, the fan on: encoder, bumper,
/// tachometer and infrared changes, each with its tick, as far as `end`;
/// `ahead`: the owner takes the pin changes before their time and stops only
/// where it is told.
fn against_a_station(ahead: bool, end: u64) -> Vec<(u64, Change)> {
    let out = Duty(0.5);
    let mut world = World::new(crate::description::s50().clone());
    world.power_on(0, &out);
    world.start(0, &out);
    let ground = crate::dock::fixture([1., 1.5, 0.]);
    let grid = ".".repeat(3600);
    let room = Room {
        width: 60,
        height: 60,
        cell: 0.05,
        at: [1.6, 1.5, std::f64::consts::PI],
        grid: &grid,
        edge: None,
        ground: &ground,
    };
    let room = world.survey(0, &room).unwrap();
    world.enter(0, room, &out);
    let (mut now, mut all) = (0, Vec::new());
    while now < end {
        all.extend(world.step(now, &out).into_iter().map(|c| (now, c)));
        let next = if ahead {
            let scan = (now / (10 * crate::tick::PER_MS) + 1) * 10 * crate::tick::PER_MS;
            world.take_settled(scan.min(end), &mut all)
        } else {
            world.next_event().min(end)
        };
        now = next.max(now + 1);
    }
    all
}

/// What is taken ahead is what a stepped world would have said, at the same
/// ticks and in the same order.
#[test]
fn changes_taken_ahead_are_those_of_a_world_stepped_at_each() {
    let end = 3 * crate::tick::PER_SECOND;
    let stepped = against_a_station(false, end);
    for kind in [
        |c: &Change| matches!(c, Change::Encoder { .. }),
        |c: &Change| matches!(c, Change::Bumper { closed: true, .. }),
        |c: &Change| matches!(c, Change::Tach(_)),
        |c: &Change| matches!(c, Change::Receiver { high: false, .. }),
    ] {
        assert!(stepped.iter().any(|(_, c)| kind(c)), "not all kinds");
    }
    let ahead = against_a_station(true, end);
    let first = stepped.iter().zip(&ahead).position(|(a, b)| a != b);
    assert_eq!(first.map(|n| (&stepped[n], &ahead[n])), None);
    assert_eq!(stepped.len(), ahead.len());
}
