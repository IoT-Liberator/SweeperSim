// SPDX-License-Identifier: Apache-2.0
//! Two processors of one kind in one robot, two emulated STM32F103: what comes
//! out of each is told apart by its slot, from the chip to the record.

use super::{feed::Feed, json, rows::*, store::EventStore};
use crate::{
    description::{self, ProcessorSpec, Role},
    processor::tests::guest,
    robot_classes::roborock_s50::{events::Reader, linux::Report, mcu},
    session::*,
    tick,
};
use std::{num::NonZeroUsize, sync::Mutex};

const SLOTS: [&str; 2] = ["front", "rear"];

/// The transfers of one chip on its serial link, as it echoes `byte`.
fn echoed(byte: u8) -> Vec<[u64; 4]> {
    let options = mcu::Options {
        external: true,
        image: Default::default(),
        ram_kib: 64,
    };
    let mut half = mcu::McuHalf::boot(&options, &guest(), description::s50().clone()).unwrap();
    // Past the program's set-up of its port.
    while half.ticks < tick::PER_MS {
        half.advance_batch(&options, tick::PER_MS).unwrap();
    }
    half.enqueue(half.ticks, [byte]);
    while half.ticks < 3 * tick::PER_MS {
        half.advance_batch(&options, 3 * tick::PER_MS).unwrap();
    }
    half.events
}

#[test]
fn what_two_chips_of_one_kind_do_is_told_apart() {
    let processors: Vec<ProcessorSpec> = SLOTS
        .into_iter()
        .zip([Role::Navigation, Role::Motion])
        .map(|(name, role)| ProcessorSpec {
            name: name.into(),
            chip: "STM32F103".into(),
            role,
            linux: false,
        })
        .collect();
    let key = SessionKey {
        id: SessionId::from_serial(1).unwrap(),
        generation: Generation(0),
    };
    let mut store = EventStore::new(key, 1 << 20, &processors);
    for (mine, byte) in [b'F', b'R'].into_iter().enumerate() {
        // A reader tells a motion processor's reports: its own slot is second.
        let mut reader = Reader::new([SLOTS[1 - mine].into(), SLOTS[mine].into()], None);
        let reports = [
            Report::McuEvents {
                rows: echoed(byte),
                epochs: Some((0, 0)),
            },
            Report::McuConsole {
                text: format!("chip {}", char::from(byte)),
                at: Some(0),
            },
            Report::McuReset {
                source: "IWDG",
                ticks: 0,
                count: 1,
                at: Some(0),
            },
        ];
        for report in &reports {
            reader
                .read(0, report)
                .events
                .into_iter()
                .for_each(|happening| store.push(happening));
        }
    }
    // What the navigating processor says about itself.
    let mut reader = Reader::new(SLOTS.map(String::from), None);
    reader
        .read(0, &Report::Notice("says front".into()))
        .events
        .into_iter()
        .for_each(|h| store.push(h));

    let of = |slot: &str| {
        let mut query = EventQuery {
            since: None,
            from: None,
            before: None,
            filter: EventFilter::default(),
            limit: NonZeroUsize::new(1000).unwrap(),
            max_bytes: NonZeroUsize::new(1 << 20).unwrap(),
        };
        query.filter.domains.push(Domain::Slot(SlotId(slot.into())));
        store.query(&query).unwrap().items
    };
    for (slot, byte, noticed) in [("front", b'F', 1), ("rear", b'R', 0)] {
        let entries = of(slot);
        assert!(
            entries
                .iter()
                .all(|entry| entry.slot == Some(SlotId(slot.into()))),
            "{entries:?}"
        );
        let port = |name: &str| ChannelId(format!("{slot}.usart2.{name}"));
        for wanted in [port("tx"), port("rx")] {
            let value = ChannelValue::Bytes(vec![byte]);
            assert!(entries.iter().any(|e| e.event
                == Event::Channel {
                    id: wanted.clone(),
                    value: value.clone()
                }));
        }
        let line = format!("chip {}", char::from(byte)).into_bytes();
        let console = Event::ConsoleLine {
            channel: ChannelId(format!("{slot}.usart1.tx")),
            bytes: line,
        };
        assert!(entries.iter().any(|e| e.event == console), "{entries:?}");
        let fault = entries
            .iter()
            .find(|e| matches!(e.event, Event::Fault { .. }))
            .expect("its fault");
        assert!(json::event(fault, 0).contains(&format!(r#""slot":"{slot}""#)));
        assert_eq!(
            entries
                .iter()
                .filter(|e| matches!(e.event, Event::Log(_)))
                .count(),
            noticed
        );
    }

    let store = Mutex::new(store);
    let slots = SLOTS.map(String::from).to_vec();
    let mut feed = Feed::new([].into_iter(), [].into_iter(), slots);
    let mut marks = [MarkRow::default(); 8];
    let count = feed.marks(&store, 0, &mut marks).unwrap().count;
    let faults: Vec<f64> = marks[..count]
        .iter()
        .filter(|m| m.kind == MARK_FAULT)
        .map(|m| m.value)
        .collect();
    assert_eq!(faults, [1.0, 2.0]);
}
