// SPDX-License-Identifier: Apache-2.0
//! The rows made of a session's events. Each history reads the events with a
//! cursor of its own, when it is asked for: nothing is made of a kind nobody
//! reads, and no run waits for a reader.

use super::{
    history::{History, Taken},
    latest::Latest,
    rows::*,
    store::EventStore,
    trail::Trail,
};
use crate::session::{ChannelValue, DropSource, Event, EventEntry, FaultKind, SessionState};
use std::sync::Mutex;

/// Rows held for a reader that lags.
const HELD: usize = 1 << 16;

/// What the console rows of the engine's own lines are filed under.
const ENGINE: &str = "engine";

/// Log lines that carry data for a program, which has its own rows.
const DATA_LINES: [&str; 5] = ["SCAN_RAYS", "POSE ", "ROBOT_MAP_", "LINUX_EVENTS", "LINK "];

/// A history made of the events.
struct Drawn<T> {
    /// The next event to look at.
    next: u64,
    rows: History<T>,
}

impl<T: Copy> Drawn<T> {
    fn new() -> Self {
        Self {
            next: 0,
            rows: History::new(HELD),
        }
    }

    /// Take in what the session has told since the last time, under the
    /// store's lock. Rows of events the session no longer holds are lost.
    fn pull(
        &mut self,
        store: &Mutex<EventStore>,
        mut make: impl FnMut(&EventEntry, &mut History<T>),
    ) {
        let store = store.lock().unwrap_or_else(|e| e.into_inner());
        let (lost, events) = store.since(self.next);
        if lost > 0 {
            self.rows.lose(lost);
        }
        events.for_each(|entry| make(entry, &mut self.rows));
        self.next = store.appended();
    }
}

/// The names rows give by number: signals and channels, those the session
/// declares first and others as they are met.
pub(super) struct Names {
    lists: [Vec<String>; 2],
    rows: History<NameRow>,
}

impl Names {
    fn new() -> Self {
        Self {
            lists: Default::default(),
            rows: History::new(HELD),
        }
    }

    pub(super) fn id(&mut self, list: u32, name: &str) -> u32 {
        let names = &mut self.lists[list as usize];
        if let Some(id) = names.iter().position(|held| held == name) {
            return id as u32;
        }
        let id = names.len() as u32;
        names.push(name.into());
        self.rows.push(NameRow {
            list,
            id,
            name: text(name),
        });
        id
    }
}

pub(super) struct Feed {
    poses: Drawn<PoseRow>,
    trail: Latest<Trail>,
    /// The placing of the robot the trail begins after.
    trail_from: u64,
    signals: Drawn<SignalRow>,
    marks: Drawn<MarkRow>,
    console: Drawn<ConsoleRow>,
    pub(super) names: Names,
    /// The robot's processor slots, as its catalog lists them.
    slots: Vec<String>,
}

fn fault_id(kind: FaultKind) -> u32 {
    match kind {
        FaultKind::Cpu => 0,
        FaultKind::KernelPanic => 1,
        FaultKind::WatchdogReset => 2,
        FaultKind::ProcessorReset => 3,
    }
}

fn loss_id(source: DropSource) -> u32 {
    match source {
        DropSource::Producer => 0,
        DropSource::Recorder => 1,
        DropSource::Subscriber => 2,
    }
}

fn mark(entry: &EventEntry, names: &mut Names, slots: &[String]) -> Option<MarkRow> {
    let (kind, id, value) = match &entry.event {
        Event::State(SessionState::Running) => (MARK_RUNNING, 0, 0.0),
        Event::State(SessionState::Paused) => (MARK_PAUSED, 0, 0.0),
        Event::State(SessionState::Stopped) => (MARK_STOPPED, 0, 0.0),
        Event::State(SessionState::Failed) => (MARK_FAILED, 0, 0.0),
        Event::Tracing(on) => (MARK_TRACING, 0, f64::from(u8::from(*on))),
        Event::Key {
            button,
            acknowledged,
        } => {
            let id = names.id(CHANNEL_NAMES, &format!("panel.key.{button}"));
            (MARK_KEY, id, f64::from(u8::from(*acknowledged)))
        }
        Event::Channel {
            id,
            value: ChannelValue::Digital(down),
        } if id.0.starts_with("panel.key.") => (
            MARK_KEY,
            names.id(CHANNEL_NAMES, &id.0),
            f64::from(u8::from(*down)),
        ),
        Event::Fault { slot, kind, .. } => {
            let number = slot
                .as_ref()
                .map_or(0, |slot| processor_number(slots, &slot.0));
            (MARK_FAULT, fault_id(*kind), f64::from(number))
        }
        Event::InjectionApplied(id) => (MARK_INPUT, id.0.get() as u32, 0.0),
        Event::Loss { source, count, .. } => (MARK_LOSS, loss_id(*source), *count as f64),
        _ => return None,
    };
    Some(MarkRow {
        ns: entry.stamp.time.0,
        kind,
        id,
        value,
    })
}

/// The rows of one console line, as many as its bytes need.
fn console(ns: u64, channel: u32, line: &[u8], rows: &mut History<ConsoleRow>) {
    let mut parts = line.chunks(48).peekable();
    loop {
        let part = parts.next().unwrap_or_default();
        let ends = parts.peek().is_none();
        let mut row = ConsoleRow {
            ns,
            channel,
            length: part.len() as u16,
            ends: u16::from(ends),
            ..Default::default()
        };
        row.bytes[..part.len()].copy_from_slice(part);
        rows.push(row);
        if ends {
            return;
        }
    }
}

impl Feed {
    /// With the names the session declares and the robot's processor slots.
    pub(super) fn new<'a>(
        signals: impl Iterator<Item = &'a str>,
        channels: impl Iterator<Item = &'a str>,
        slots: Vec<String>,
    ) -> Self {
        let mut names = Names::new();
        signals.for_each(|name| {
            names.id(SIGNAL_NAMES, name);
        });
        channels.for_each(|name| {
            names.id(CHANNEL_NAMES, name);
        });
        Self {
            poses: Drawn::new(),
            trail: Latest::default(),
            trail_from: 0,
            signals: Drawn::new(),
            marks: Drawn::new(),
            console: Drawn::new(),
            names,
            slots,
        }
    }

    /// The poses told since the last time, and the trail of those since the
    /// robot was last put somewhere, after `placed` events.
    fn pull_poses(&mut self, store: &Mutex<EventStore>, placed: u64) {
        let (trail, from) = (&mut self.trail, &mut self.trail_from);
        let mut anew = |trail: &mut Latest<Trail>, sequence: u64| {
            if placed > *from && sequence >= placed {
                *from = placed;
                trail.update(|trail| {
                    let held = !trail.points.is_empty();
                    *trail = Trail::default();
                    held
                });
            }
        };
        self.poses.pull(store, |entry, rows| {
            if let Event::Truth(truth) = &entry.event {
                let [x, y, _] = truth.pose.position_m;
                rows.push(PoseRow {
                    ns: truth.at.0,
                    x,
                    y,
                    yaw: truth.pose.rpy_rad[2],
                });
                anew(trail, entry.cursor.next);
                trail.update(|trail| trail.push([x, y]));
            }
        });
        // Placed, and nowhere since: there is no trail.
        anew(trail, u64::MAX);
    }

    pub(super) fn poses(
        &mut self,
        store: &Mutex<EventStore>,
        placed: u64,
        after: u64,
        out: &mut [PoseRow],
    ) -> Option<Taken> {
        self.pull_poses(store, placed);
        self.poses.rows.read(after, out)
    }

    pub(super) fn trail(
        &mut self,
        store: &Mutex<EventStore>,
        placed: u64,
        after: u64,
        out: &mut [[f64; 2]],
    ) -> Option<Taken> {
        self.pull_poses(store, placed);
        self.trail.read(after, out, |trail| &trail.points)
    }

    pub(super) fn signals(
        &mut self,
        store: &Mutex<EventStore>,
        after: u64,
        out: &mut [SignalRow],
    ) -> Option<Taken> {
        let names = &mut self.names;
        self.signals.pull(store, |entry, rows| {
            if let Event::Signal { id, value } = &entry.event {
                let signal = names.id(SIGNAL_NAMES, &id.0);
                rows.push(SignalRow {
                    ns: entry.stamp.time.0,
                    signal,
                    reserved: 0,
                    value: *value,
                });
            }
        });
        self.signals.rows.read(after, out)
    }

    pub(super) fn marks(
        &mut self,
        store: &Mutex<EventStore>,
        after: u64,
        out: &mut [MarkRow],
    ) -> Option<Taken> {
        let (names, slots) = (&mut self.names, &self.slots);
        self.marks.pull(store, |entry, rows| {
            if let Some(row) = mark(entry, names, slots) {
                rows.push(row);
            }
        });
        self.marks.rows.read(after, out)
    }

    pub(super) fn console(
        &mut self,
        store: &Mutex<EventStore>,
        after: u64,
        out: &mut [ConsoleRow],
    ) -> Option<Taken> {
        let names = &mut self.names;
        self.console.pull(store, |entry, rows| {
            let (channel, line) = match &entry.event {
                Event::ConsoleLine { channel, bytes } => (channel.0.as_str(), bytes.as_slice()),
                Event::Log(text) if !DATA_LINES.iter().any(|data| text.starts_with(data)) => {
                    (ENGINE, text.as_bytes())
                }
                Event::Host(text) => (ENGINE, text.as_bytes()),
                Event::Fault { detail, .. } => (ENGINE, detail.as_bytes()),
                _ => return,
            };
            console(
                entry.stamp.time.0,
                names.id(CHANNEL_NAMES, channel),
                line,
                rows,
            );
        });
        self.console.rows.read(after, out)
    }

    /// Every name a row has given so far.
    pub(super) fn names(&self, after: u64, out: &mut [NameRow]) -> Option<Taken> {
        self.names.rows.read(after, out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::session::{
        Cursor, DropSource, Generation, SessionId, SessionKey, Stamp, VirtualTime,
    };

    #[test]
    fn a_loss_is_a_mark() {
        let session = SessionKey {
            id: SessionId::from_serial(1).unwrap(),
            generation: Generation(0),
        };
        let entry = EventEntry {
            cursor: Cursor { session, next: 0 },
            stamp: Stamp {
                time: VirtualTime(5),
                order: 0,
            },
            timing: Default::default(),
            local: None,
            slot: None,
            event: Event::Loss {
                source: DropSource::Recorder,
                channel: None,
                count: 3,
            },
        };
        let row = mark(&entry, &mut Names::new(), &[]).expect("a mark");
        assert_eq!((row.ns, row.kind, row.id), (5, 9, 1));
        assert!((row.value - 3.0).abs() < 0.5);
    }
}
