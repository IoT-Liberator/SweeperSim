// SPDX-License-Identifier: Apache-2.0
//! The transfers on the buses and the edges of the pins that the analyzer and
//! the MCU's diagram draw, from the pin rows, and the spans in which none were
//! asked for.
use crate::channels::{Source, SOURCES};
use std::collections::VecDeque;
use sweepersim_engine::{host::PinRow, view::events_csv};

/// Rows retained for the analyzer, as many as the macOS app keeps: a busy board
/// produces tens of thousands a second.
const HISTORY: usize = 2_000_000;

/// One transfer: the run's tick, its pin channel, the value and the reply.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Event(pub u64, pub Source, pub u64, pub u64);

#[derive(Default)]
pub(crate) struct Transfers {
    pub events: VecDeque<Event>,
    /// Transfers of each channel since the start.
    pub counts: [u64; SOURCES],
    /// Of each channel the places of its retained events, counted from the
    /// run's first, so that a quiet channel is found without a search.
    of: [VecDeque<u64>; SOURCES],
    /// Events dropped from the front of `events`.
    dropped: u64,
    /// The spans (the run's ticks) that hold no transfers: the run was not
    /// asked for them, or they were lost.
    pub gaps: Vec<(u64, Option<u64>)>,
    /// How often the spans have changed.
    pub gap_revision: u64,
}

/// The channel of the pin `name`, which is `slot.pin` or the pin alone; none
/// that is not drawn.
fn channel(name: &str) -> Option<Source> {
    Source::ALL.into_iter().find(|source| {
        name.strip_suffix(source.pin())
            .is_some_and(|slot| slot.is_empty() || slot.ends_with('.'))
    })
}

impl Transfers {
    /// `channels` names the channel ids of the rows.
    pub(crate) fn take(&mut self, rows: &[PinRow], channels: &[String]) {
        for row in rows {
            let name = channels
                .get(row.channel as usize)
                .map_or("", String::as_str);
            let Some(channel) = channel(name) else {
                continue;
            };
            // The scanner's bytes are told a burst at a time.
            let count = if channel == Source::Scanner {
                u64::from(row.reply)
            } else {
                1
            };
            let total = &mut self.counts[channel as usize];
            *total = total.saturating_add(count);
            self.keep(Event(
                crate::ticks(row.ns),
                channel,
                row.value.into(),
                row.reply.into(),
            ));
        }
    }

    pub(crate) fn keep(&mut self, event: Event) {
        if self.events.len() == HISTORY {
            if let Some(oldest) = self.events.pop_front() {
                self.of[oldest.1 as usize].pop_front();
                self.dropped += 1;
            }
        }
        self.of[event.1 as usize].push_back(self.dropped + self.events.len() as u64);
        self.events.push_back(event);
    }

    /// How many events of `source` are retained.
    pub(crate) fn retained(&self, source: Source) -> usize {
        self.of[source as usize].len()
    }

    /// The event of `source` at `index`, the oldest retained one being 0.
    pub(crate) fn of(&self, source: Source, index: usize) -> Event {
        self.events[(self.of[source as usize][index] - self.dropped) as usize]
    }

    /// How many events of `source` came up to `tick`.
    pub(crate) fn upto(&self, source: Source, tick: u64) -> usize {
        self.of[source as usize]
            .partition_point(|&at| self.events[(at - self.dropped) as usize].0 <= tick)
    }

    /// Note that the transfers from the tick `from` to `to` are lost.
    pub(crate) fn lost(&mut self, from: u64, to: u64) {
        self.gap_revision += 1;
        let at = self.gaps.partition_point(|gap| gap.0 <= from);
        self.gaps.insert(at, (from, Some(to.max(from))));
        // Spans that meet are one.
        for gap in std::mem::take(&mut self.gaps) {
            match self.gaps.last_mut() {
                Some(last) if last.1.is_none_or(|end| gap.0 <= end) => {
                    last.1 = last.1.zip(gap.1).map(|(a, b)| a.max(b));
                }
                _ => self.gaps.push(gap),
            }
        }
    }

    /// Note that transfers are asked for from the tick `now` on, or no more.
    pub(crate) fn mark_tracing(&mut self, on: bool, now: u64) {
        match self.gaps.last_mut() {
            Some(gap) if on && gap.1.is_none() => gap.1 = Some(now.max(gap.0)),
            Some(gap) if !on && gap.1.is_none() => return,
            last if !on => {
                let from = last.and_then(|g| g.1).unwrap_or(0).max(now);
                self.gaps.push((from, None));
            }
            _ => return,
        }
        self.gap_revision += 1;
    }

    /// The tick of the newest transfer.
    pub(crate) fn newest(&self) -> u64 {
        self.events.back().map_or(0, |e| e.0)
    }
}

/// The transfers, in the order of their ticks, as the CSV the analyzer
/// exports. A span that was not recorded up to `end` is a row of no channel,
/// with the tick at which recording began again.
pub(crate) fn csv<'a>(
    events: impl Iterator<Item = &'a Event>,
    gaps: &[(u64, Option<u64>)],
    end: u64,
) -> String {
    let mut spans = gaps.iter().filter(|g| g.0 <= end).peekable();
    let span = |&(from, to): &(u64, Option<u64>)| [from, 0, to.unwrap_or(0), 0];
    let mut rows = Vec::new();
    for e in events {
        while let Some(gap) = spans.next_if(|g| g.0 <= e.0) {
            rows.push(span(gap));
        }
        rows.push([e.0, e.1 as u64, e.2, e.3]);
    }
    rows.extend(spans.map(span));
    events_csv(rows.into_iter()).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::strings as s;

    #[test]
    fn unrecorded_spans_open_and_close_once() {
        let mut transfers = Transfers::default();
        transfers.mark_tracing(true, 1);
        transfers.mark_tracing(false, 5);
        transfers.mark_tracing(false, 7);
        transfers.mark_tracing(true, 9);
        transfers.mark_tracing(false, 3);
        assert_eq!(transfers.gaps, [(5, Some(9)), (9, None)]);
    }

    #[test]
    fn lost_spans_stand_among_the_others_in_order() {
        let mut transfers = Transfers::default();
        transfers.mark_tracing(false, 50);
        transfers.lost(10, 20);
        transfers.lost(15, 30);
        transfers.lost(60, 70);
        assert_eq!(transfers.gaps, [(10, Some(30)), (50, None)]);
        transfers.mark_tracing(true, 80);
        transfers.lost(90, 95);
        assert_eq!(
            transfers.gaps,
            [(10, Some(30)), (50, Some(80)), (90, Some(95))]
        );
    }

    #[test]
    fn pins_are_counted_and_listed_by_the_channel_they_are_on() {
        let channels = ["mcu.usart1.tx", "ap.scanner", "ap.supply", "bumpers"].map(String::from);
        let row = |ns, channel, value, reply| PinRow {
            ns,
            channel,
            value,
            reply,
            ..PinRow::default()
        };
        let mut transfers = Transfers::default();
        transfers.take(
            &[
                row(1, 0, 65, 0),
                row(2, 1, 1, 127),
                row(3, 2, 0, 3300),
                row(4, 3, 1, 0),
            ],
            &channels,
        );
        assert_eq!(
            (
                transfers.counts[Source::ConsoleTx as usize],
                transfers.counts[Source::Scanner as usize],
                transfers.counts[Source::Bumper as usize]
            ),
            (1, 127, 1)
        );
        assert_eq!(transfers.events.len(), 3);
        // The run's tick, not the processor's: 3 ns are no whole tick.
        assert_eq!(transfers.events.back().map(|e| e.0), Some(1));
        let text = csv(transfers.events.iter(), &[], u64::MAX);
        assert_eq!(text.lines().count(), 4);
        assert!(text.contains("LiDAR UART,1,127") && !text.contains("3300"));
    }

    #[test]
    fn the_csv_says_what_the_screens_say() {
        let events = [
            Event(72_000, Source::Keys, 1, 0),
            Event(360_000, Source::Bumper, 2, 0),
        ];
        let gaps = [(144_000, Some(288_000)), (432_000, None), (900_000, None)];
        let text = csv(events.iter(), &gaps, 720_000);
        let lines: Vec<_> = text.lines().skip(1).collect();
        let (keys, gap) = (s::analyzer_channel_buttons(), s::analyzer_not_recorded());
        assert_eq!(
            lines,
            [
                format!("72000,1.000000,{keys},1,0"),
                format!("144000,2.000000,{gap},288000,"),
                format!("360000,5.000000,{},2,0", s::analyzer_channel_bumper()),
                format!("432000,6.000000,{gap},,"),
            ]
        );
    }
}
