// SPDX-License-Identifier: Apache-2.0
//! Retained events of one generation, bounded by bytes, read by cursor.

use crate::description::ProcessorSpec;
use crate::robot_classes::Happening;
use crate::session::{
    Cursor, CursorPosition, Domain, Event, EventEntry, EventFilter, EventPage, EventQuery,
    LossCounts, SessionError, SessionKey, SessionResult, SlotId, Stamp,
};
use std::collections::VecDeque;

pub(crate) struct EventStore {
    key: SessionKey,
    entries: VecDeque<(EventEntry, usize)>,
    /// Sequence number of the oldest retained entry.
    oldest: u64,
    bytes: usize,
    limit: usize,
    losses: LossCounts,
    /// Events ever appended in this generation.
    appended: u64,
    /// The robot's processor that navigates.
    navigation: SlotId,
}

/// Rough retained size: the entry plus its heap payload.
fn weight(entry: &EventEntry) -> usize {
    let payload = match &entry.event {
        Event::Channel { id, value } => {
            id.0.len()
                + match value {
                    crate::session::ChannelValue::Bytes(bytes) => bytes.len(),
                    _ => 0,
                }
        }
        Event::ConsoleLine { channel, bytes } => channel.0.len() + bytes.len(),
        Event::Signal { id, .. } => id.0.len(),
        Event::Truth(truth) => truth.wheels.len() * 48 + truth.contacts.len() * 96,
        Event::Sensor(sensor) => {
            sensor.sensor.0.len()
                + match &sensor.value {
                    crate::session::SensorValue::LidarFrame { frame, rays } => {
                        frame.len() + rays.len() * std::mem::size_of::<crate::session::LidarRay>()
                    }
                    _ => 0,
                }
        }
        Event::Estimate(estimate) => estimate.frame.len() + estimate.raw.len() * 128,
        Event::Fault { detail, .. } => detail.len(),
        Event::Log(text) | Event::Host(text) => text.len(),
        Event::Key { button, .. } => button.len(),
        Event::Contact(_)
        | Event::InjectionApplied(_)
        | Event::State(_)
        | Event::Tracing(_)
        | Event::Loss { .. } => 0,
    };
    std::mem::size_of::<EventEntry>() + payload
}

fn matches(filter: &EventFilter, domain: Domain, event: &Event) -> bool {
    if !filter.domains.is_empty() && !filter.domains.contains(&domain) {
        return false;
    }
    if filter.channels.is_empty() && filter.signals.is_empty() {
        return true;
    }
    let channel = match event {
        Event::Channel { id, .. } => Some(id),
        Event::ConsoleLine { channel, .. } => Some(channel),
        _ => None,
    };
    let signal = match event {
        Event::Signal { id, .. } => Some(id),
        _ => None,
    };
    channel.is_some_and(|id| filter.channels.contains(id))
        || signal.is_some_and(|id| filter.signals.contains(id))
}

impl EventStore {
    pub(crate) fn new(key: SessionKey, limit: usize, processors: &[ProcessorSpec]) -> Self {
        let navigation = processors
            .iter()
            .find(|p| p.navigates())
            .expect("checked by Robot::parse");
        Self {
            navigation: SlotId(navigation.name.clone()),
            key,
            entries: VecDeque::new(),
            oldest: 0,
            bytes: 0,
            limit,
            losses: LossCounts::default(),
            appended: 0,
        }
    }

    /// An empty store of the same robot's next generation.
    pub(crate) fn restarted(&self, key: SessionKey, limit: usize) -> Self {
        Self {
            key,
            entries: VecDeque::new(),
            oldest: 0,
            bytes: 0,
            limit,
            losses: LossCounts::default(),
            appended: 0,
            navigation: self.navigation.clone(),
        }
    }

    /// Whose event this is: the processor's it came out of, whatever its
    /// channel is called.
    pub(crate) fn event_domain(&self, entry: &EventEntry) -> Domain {
        if let Some(slot) = &entry.slot {
            return Domain::Slot(slot.clone());
        }
        match &entry.event {
            Event::Channel { .. }
            | Event::ConsoleLine { .. }
            | Event::Signal { .. }
            | Event::Contact(_)
            | Event::Truth(_)
            | Event::Sensor(_)
            | Event::Key { .. } => Domain::World,
            Event::Estimate(_) => Domain::Slot(self.navigation.clone()),
            Event::Fault {
                slot: Some(slot), ..
            } => Domain::Slot(slot.clone()),
            Event::Fault { slot: None, .. }
            | Event::Log(_)
            | Event::Host(_)
            | Event::InjectionApplied(_)
            | Event::State(_)
            | Event::Tracing(_)
            | Event::Loss { .. } => Domain::Engine,
        }
    }

    pub(crate) fn appended(&self) -> u64 {
        self.appended
    }

    pub(crate) fn losses(&self) -> LossCounts {
        self.losses
    }

    pub(crate) fn push(
        &mut self,
        Happening {
            time,
            timing,
            local,
            slot,
            event,
        }: Happening,
    ) {
        let sequence = self.appended;
        let entry = EventEntry {
            cursor: Cursor {
                session: self.key,
                next: sequence,
            },
            // Equal times keep their order of publication.
            stamp: Stamp {
                time,
                order: sequence,
            },
            timing,
            local,
            slot,
            event,
        };
        let size = weight(&entry);
        self.entries.push_back((entry, size));
        self.bytes += size;
        self.appended += 1;
        while self.bytes > self.limit && self.entries.len() > 1 {
            let (_, size) = self.entries.pop_front().unwrap();
            self.bytes -= size;
            self.oldest += 1;
            self.losses.recorder += 1;
        }
    }

    fn cursor(&self, next: u64) -> Cursor {
        Cursor {
            session: self.key,
            next,
        }
    }

    /// How many events from the sequence number `since` on are no longer
    /// held, and those that are. The next look begins at [`Self::appended`].
    pub(crate) fn since(&self, since: u64) -> (u64, impl Iterator<Item = &EventEntry>) {
        let from = since.clamp(self.oldest, self.appended);
        let held = self
            .entries
            .range((from - self.oldest) as usize..)
            .map(|(entry, _)| entry);
        (self.oldest.saturating_sub(since), held)
    }

    pub(crate) fn query(&self, query: &EventQuery) -> SessionResult<EventPage> {
        let oldest = self.cursor(self.oldest);
        let tail = self.cursor(self.appended);
        let mut skipped = 0;
        let mut position = match query.since {
            None => self.oldest,
            Some(since) => match since.position(oldest, tail) {
                CursorPosition::Ready => since.next,
                CursorPosition::Evicted {
                    resume,
                    skipped: lost,
                } => {
                    skipped = lost;
                    resume.next
                }
                CursorPosition::WrongTimeline => {
                    return Err(SessionError::InvalidArgument {
                        detail: "cursor belongs to another session or generation".into(),
                    })
                }
                CursorPosition::Ahead => {
                    return Err(SessionError::InvalidArgument {
                        detail: "cursor is beyond the end of the stream".into(),
                    })
                }
            },
        };
        let mut items = Vec::new();
        let mut bytes = 0usize;
        let mut more = false;
        while position < self.appended {
            let (entry, size) = &self.entries[(position - self.oldest) as usize];
            let time = entry.stamp.time;
            let in_window = query.from.is_none_or(|from| time >= from)
                && query.before.is_none_or(|before| time < before);
            if in_window && matches(&query.filter, self.event_domain(entry), &entry.event) {
                if items.len() == query.limit.get() {
                    more = true;
                    break;
                }
                if bytes + size > query.max_bytes.get() {
                    if items.is_empty() {
                        return Err(SessionError::InvalidArgument {
                            detail: format!("event {position} needs a byte budget of {size}"),
                        });
                    }
                    more = true;
                    break;
                }
                bytes += size;
                items.push(entry.clone());
            }
            position += 1;
        }
        Ok(EventPage {
            items,
            next: self.cursor(position),
            oldest,
            tail,
            more,
            skipped,
            losses: self.losses,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::session::VirtualTime;
    use crate::session::{ChannelId, Generation, SessionId};
    use std::num::NonZeroUsize;

    fn key() -> SessionKey {
        SessionKey {
            id: SessionId::from_serial(1).unwrap(),
            generation: Generation(0),
        }
    }

    fn store(limit: usize) -> EventStore {
        let s50 = crate::description::resolve_value("roborock_s50").unwrap();
        EventStore::new(key(), limit, &s50.robot.processors)
    }

    fn query(since: Option<Cursor>, limit: usize) -> EventQuery {
        EventQuery {
            since,
            from: None,
            before: None,
            filter: EventFilter::default(),
            limit: NonZeroUsize::new(limit).unwrap(),
            max_bytes: NonZeroUsize::new(1 << 20).unwrap(),
        }
    }

    #[test]
    fn pages_resume_from_their_cursor_and_report_eviction() {
        let one = std::mem::size_of::<EventEntry>() + 1;
        let mut store = store(3 * one);
        for i in 0..5u64 {
            store.push(Happening::at(VirtualTime(i), Event::Log(i.to_string())));
        }
        assert_eq!(store.losses().recorder, 2);
        let page = store.query(&query(None, 2)).unwrap();
        assert_eq!(page.items.len(), 2);
        assert!(page.more);
        assert_eq!(page.items[0].event, Event::Log("2".into()));
        let rest = store.query(&query(Some(page.next), 10)).unwrap();
        assert_eq!(rest.items.len(), 1);
        assert_eq!(rest.next, rest.tail);
        let early = store
            .query(&query(
                Some(Cursor {
                    session: key(),
                    next: 0,
                }),
                10,
            ))
            .unwrap();
        assert_eq!(early.skipped, 2);
        assert_eq!(early.items.len(), 3);
        let other = SessionKey {
            generation: Generation(1),
            ..key()
        };
        assert!(store
            .query(&query(
                Some(Cursor {
                    session: other,
                    next: 3
                }),
                1
            ))
            .is_err());
    }

    #[test]
    fn a_long_written_run_does_not_collect_its_events() {
        let mut store = store(crate::host::WRITTEN_EVENT_BYTES.get() as usize);
        // Two simulated hours at the rate of a library's run, about 3000 a minute.
        for i in 0..360_000u64 {
            let event = Event::Signal {
                id: crate::session::SignalId("wheel.left.duty".into()),
                value: 0.5,
            };
            store.push(Happening::at(VirtualTime(i * 20_000_000), event));
        }
        let (lost, held) = store.since(0);
        let held = held.count() as u64;
        assert_eq!(lost + held, 360_000);
        assert!(held < 150_000, "{held} events are kept");
    }

    #[test]
    fn a_slot_named_linux_owns_its_events() {
        let linux = SlotId("linux".into());
        let sdf = include_str!("../../../../robots/s50/robot.sdf")
            .replace(r#"name="ap""#, r#"name="linux""#)
            .replace(r#"processor="ap""#, r#"processor="linux""#);
        let renamed = crate::description::Robot::parse(&sdf).unwrap();
        let mut store = EventStore::new(key(), 1 << 20, &renamed.processors);
        let uart = ChannelId("linux.uart0.tx".into());
        store.push(
            Happening::at(
                VirtualTime(1),
                Event::ConsoleLine {
                    channel: uart,
                    bytes: b"boot".to_vec(),
                },
            )
            .of(&linux),
        );
        let mut q = query(None, 10);
        q.filter.domains.push(Domain::Slot(linux));
        let filed = store.event_domain(&store.query(&query(None, 1)).unwrap().items[0]);
        assert_eq!(
            store.query(&q).unwrap().items.len(),
            1,
            "filed under {filed:?}"
        );
    }

    #[test]
    fn a_name_that_looks_like_a_slot_files_nothing() {
        let mut store = store(1 << 20);
        let event = Event::Signal {
            id: crate::session::SignalId("ap.lamp".into()),
            value: 1.0,
        };
        store.push(Happening::at(VirtualTime(1), event));
        let entry = &store.query(&query(None, 1)).unwrap().items[0];
        assert_eq!(store.event_domain(entry), Domain::World);
    }

    #[test]
    fn filters_by_channel_signal_and_time() {
        let mut store = store(1 << 20);
        let uart = ChannelId("ap.uart0.tx".into());
        store.push(Happening::at(
            VirtualTime(5),
            Event::ConsoleLine {
                channel: uart.clone(),
                bytes: b"boot".to_vec(),
            },
        ));
        store.push(Happening::at(VirtualTime(9), Event::Log("x".into())));
        let mut q = query(None, 10);
        q.filter.channels.push(uart);
        assert_eq!(store.query(&q).unwrap().items.len(), 1);
        let mut q = query(None, 10);
        q.from = Some(VirtualTime(6));
        assert_eq!(
            store.query(&q).unwrap().items[0].event,
            Event::Log("x".into())
        );
        let mut q = query(None, 10);
        q.filter.domains.push(Domain::Engine);
        assert_eq!(store.query(&q).unwrap().items.len(), 1);
    }
}
