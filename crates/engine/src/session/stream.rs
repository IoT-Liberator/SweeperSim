// SPDX-License-Identifier: Apache-2.0
use super::{
    Contact, FaultKind, FirmwareEstimate, GroundTruth, SensorObservation, SessionKey, SessionState,
    SlotId, VirtualTime,
};
use std::num::NonZeroUsize;

/// Domain local to a model.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Domain {
    Slot(SlotId),
    World,
    Engine,
}

/// Canonical model name, independent of a frontend's display aliases.
#[derive(Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct ChannelId(pub String);

/// Direction from the named slot's perspective.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Direction {
    Tx,
    Rx,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ChannelKind {
    ByteStream(Direction),
    SpiExchange,
    DigitalLine,
    Pwm,
    Analog,
    Encoder,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ChannelDescriptor {
    pub id: ChannelId,
    pub aliases: Vec<String>,
    pub domain: Domain,
    pub kind: ChannelKind,
    pub can_inject: bool,
}

/// Event time and deterministic tie-breaker within the generation. `order` is
/// the order of publication, not of time: an event that was heard of late can
/// be earlier than the one before it.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct Stamp {
    pub time: VirtualTime,
    pub order: u64,
}

/// Next sequence to scan in the unified retained event stream. Cursors
/// survive filter changes, but a new filter never re-scans earlier entries.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Cursor {
    pub session: SessionKey,
    pub next: u64,
}

/// Result of positioning against the current contiguous retained suffix.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CursorPosition {
    Ready,
    Evicted { resume: Cursor, skipped: u64 },
    WrongTimeline,
    Ahead,
}

impl Cursor {
    /// Compare to a retention window's inclusive oldest and exclusive tail.
    pub fn position(self, oldest: Cursor, tail: Cursor) -> CursorPosition {
        if self.session != oldest.session || self.session != tail.session {
            return CursorPosition::WrongTimeline;
        }
        if self.next > tail.next {
            return CursorPosition::Ahead;
        }
        if self.next < oldest.next {
            return CursorPosition::Evicted {
                resume: oldest,
                skipped: oldest.next - self.next,
            };
        }
        CursorPosition::Ready
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum ChannelValue {
    /// Bytes sharing this timestamp. Different byte times use separate events.
    Bytes(Vec<u8>),
    SpiWords {
        bits: u8,
        mosi: u32,
        miso: u32,
    },
    Digital(bool),
    Pwm {
        duty: f64,
        frequency_hz: f64,
    },
    Analog {
        volts: f64,
    },
    Encoder {
        high: bool,
    },
}

/// Units and provenance of scalar samples are supplied by the catalog.
#[derive(Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct SignalId(pub String);

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SignalLayer {
    GroundTruth,
    Sensor,
    Estimate,
    Actuator,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SignalDescriptor {
    pub id: SignalId,
    pub layer: SignalLayer,
    pub unit: String,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DropSource {
    Producer,
    Recorder,
    Subscriber,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Event {
    Channel {
        id: ChannelId,
        value: ChannelValue,
    },
    ConsoleLine {
        channel: ChannelId,
        bytes: Vec<u8>,
    },
    Signal {
        id: SignalId,
        value: f64,
    },
    Contact(Contact),
    /// A ground-truth sample of the robot's physical state.
    Truth(GroundTruth),
    /// A delivery of a modelled sensor to the firmware.
    Sensor(SensorObservation),
    /// What the firmware itself believes, when it publishes it.
    Estimate(FirmwareEstimate),
    Fault {
        slot: Option<SlotId>,
        kind: FaultKind,
        detail: String,
    },
    Log(String),
    /// A sentence about how this computer keeps up with the run, such as a
    /// wait for a slow worker. It depends on the host, so it is shown to the
    /// user and left out of the run's recording, numbers and all.
    Host(String),
    InjectionApplied(super::InjectionId),
    State(SessionState),
    /// Tracing was turned on or off during the run.
    Tracing(bool),
    /// A panel key was asked of the robot, and whether its firmware took it.
    Key {
        button: String,
        acknowledged: bool,
    },
    Loss {
        source: DropSource,
        channel: Option<ChannelId>,
        count: u64,
    },
}

/// How exactly a stamp's time is known.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum StampTiming {
    /// The producer published the event at this virtual time.
    #[default]
    Exact,
    /// The producer does not time-stamp the event. It happened at or after
    /// the stamp's time, the newest time its adapter could establish.
    NotBefore,
}

/// A producer's own counter, for example MCU cycles at 72 MHz, kept when the
/// mapping to session time is not published.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct LocalTicks {
    pub domain: Domain,
    pub ticks: u64,
    pub ticks_per_second: u64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct EventEntry {
    pub cursor: Cursor,
    pub stamp: Stamp,
    pub timing: StampTiming,
    pub local: Option<LocalTicks>,
    /// The slot of the processor the event came out of; none for what no
    /// processor did.
    pub slot: Option<SlotId>,
    pub event: Event,
}

/// Filter saved events by domain or exact channel/signal IDs; empty lists
/// impose no restriction. Raw events remain available for adapter decoders.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EventFilter {
    pub domains: Vec<Domain>,
    pub channels: Vec<ChannelId>,
    pub signals: Vec<SignalId>,
}

/// Times form a half-open range. The page starts at the cursor, the time or
/// the oldest entry kept.
#[derive(Clone, Debug, PartialEq)]
pub struct EventQuery {
    pub since: Option<Cursor>,
    pub from: Option<VirtualTime>,
    pub before: Option<VirtualTime>,
    pub filter: EventFilter,
    pub limit: NonZeroUsize,
    pub max_bytes: NonZeroUsize,
}

#[derive(Clone, Debug, PartialEq)]
pub struct EventPage {
    pub items: Vec<EventEntry>,
    pub next: Cursor,
    pub oldest: Cursor,
    pub tail: Cursor,
    pub more: bool,
    /// Number of evicted sequence positions skipped, before filtering.
    pub skipped: u64,
    /// Total loss counters for this generation, including producer losses.
    pub losses: LossCounts,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct LossCounts {
    pub producer: u64,
    /// Events the session no longer holds in memory. The file of a run has
    /// them: what it lacks is its summary's `events_skipped`.
    pub recorder: u64,
    pub subscriber: u64,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::session::{Generation, SessionId};

    fn cursor(host_id: u64, generation: u64, next: u64) -> Cursor {
        Cursor {
            session: SessionKey {
                id: SessionId::from_serial(host_id).unwrap(),
                generation: Generation(generation),
            },
            next,
        }
    }

    #[test]
    fn cursor_reports_eviction_and_accepts_tail() {
        let oldest = cursor(1, 0, 3);
        let tail = cursor(1, 0, 9);
        assert_eq!(
            cursor(1, 0, 1).position(oldest, tail),
            CursorPosition::Evicted {
                resume: oldest,
                skipped: 2
            }
        );
        assert_eq!(oldest.position(oldest, tail), CursorPosition::Ready);
        assert_eq!(tail.position(oldest, tail), CursorPosition::Ready);
        assert_eq!(
            cursor(1, 0, 10).position(oldest, tail),
            CursorPosition::Ahead
        );
    }

    #[test]
    fn cursors_cannot_cross_sessions_or_reset_boundaries() {
        let current = cursor(1, 1, 0);
        assert_eq!(
            cursor(1, 0, 0).position(current, current),
            CursorPosition::WrongTimeline
        );
        assert_eq!(
            cursor(2, 1, 0).position(current, current),
            CursorPosition::WrongTimeline
        );
    }
}
