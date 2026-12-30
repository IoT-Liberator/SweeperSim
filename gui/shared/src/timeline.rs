// SPDX-License-Identifier: Apache-2.0
//! The analyzer's channels: what happened when.
use crate::{
    channels,
    channels::{data, Source},
    strings as s, Session, HZ,
};

/// The transfers a table of bytes lists, newest first.
const ROWS: usize = 300;
/// The marks a lane gets at most, about one for each pixel of a wide window.
const MARKS: u64 = 2000;

pub struct Lane {
    /// Its place in the list of channels.
    pub channel: usize,
    pub name: String,
    pub linux: bool,
    /// A line that is high or low.
    pub level: bool,
    /// The panel's keys and the bumper, whose marks cross every lane.
    pub input: bool,
    /// Newest first: the place in the window and the value.
    pub markers: Vec<(f64, u64)>,
    pub value: Option<u64>,
    /// Spans of the window, as fractions of it, that were not recorded.
    pub gaps: Vec<(f64, f64)>,
}

/// The transfers up to the analyzer's cursor, as text in columns.
pub struct Bytes {
    pub header: String,
    pub rows: String,
    /// The retained transfers up to the cursor, and all retained.
    pub shown: usize,
    pub total: usize,
}

impl Session {
    /// The channels a view lists: those of the processors it is asked for.
    /// Without a Linux that runs, its channels are not listed.
    fn listed(&self, mcu: bool, linux: bool) -> impl Iterator<Item = usize> + '_ {
        let mcu = mcu && self.parts.motor_controller;
        let linux = linux && self.config.board();
        (0..data().channels.len()).filter(
            move |&i| {
                if data().channels[i].linux {
                    linux
                } else {
                    mcu
                }
            },
        )
    }

    /// The tick the cursor at `review` stands on.
    fn end(&self, review: u64) -> u64 {
        review.min(self.ticks().max(self.transfers.newest()))
    }

    /// The table of one channel's bytes, or of every listed channel.
    pub fn bytes(&self, review: u64, channel: Option<usize>, mcu: bool, linux: bool) -> Bytes {
        let ms = |tick: u64| format!("{:.3}", tick as f64 / (HZ / 1000.));
        let listed: Vec<usize> = self.listed(mcu, linux).collect();
        let channel = channel.filter(|i| listed.contains(i));
        let mut sources: Vec<Source> = match channel {
            Some(i) => vec![data().channels[i].source],
            None => listed.iter().map(|&i| data().channels[i].source).collect(),
        };
        sources.dedup();
        let end = self.end(review);
        let (mut shown, mut total) = (0, 0);
        let mut events = Vec::new();
        for &source in &sources {
            let upto = self.transfers.upto(source, review);
            shown += upto;
            total += self.transfers.retained(source);
            events.extend((upto.saturating_sub(ROWS)..upto).map(|i| self.transfers.of(source, i)));
        }
        events.sort_by_key(|e| std::cmp::Reverse((e.0, e.1)));
        events.truncate(ROWS);
        // Newest first. An unrecorded span is a line of its own between the
        // transfers on either side of it.
        let mut spans = self
            .transfers
            .gaps
            .iter()
            .rev()
            .filter(|g| g.0 <= end)
            .peekable();
        let words = |g: &(u64, Option<u64>)| match g.1 {
            Some(to) => format!(
                "--- {} ---",
                s::analyzer_not_recorded_range(&ms(g.0), &ms(to))
            ),
            None => format!("--- {} ---", s::analyzer_stopped_at(&ms(g.0))),
        };
        let name = |source| match channel {
            Some(_) => String::new(),
            None => format!("{:16} ", channels::source_name(source, &self.board)),
        };
        let header = format!(
            "{:>12} {}{:<6} {:<6} {}",
            s::analyzer_time_column(),
            match channel {
                Some(_) => String::new(),
                None => format!("{:16} ", s::analyzer_channel_column()),
            },
            s::analyzer_data(),
            "MISO",
            "ASCII"
        );
        let mut lines = Vec::new();
        for e in &events {
            while let Some(gap) = spans.next_if(|g| g.0 >= e.0) {
                lines.push(words(gap));
            }
            let level = data().channels.iter().any(|c| c.source == e.1 && c.level);
            let ascii = u8::try_from(e.2)
                .ok()
                .filter(|b| !level && e.1 != Source::Imu && (b.is_ascii_graphic() || *b == b' '))
                .map_or('·', char::from);
            lines.push(format!(
                "{:>12} {}{:<6} {:<6} {}",
                ms(e.0),
                name(e.1),
                format!("{:02X}", e.2),
                // The other byte of an exchange; the bytes a burst stands for.
                match e.1 {
                    Source::Imu => format!("{:02X}", e.3),
                    Source::Scanner => format!("{} B", e.3),
                    _ => String::new(),
                },
                ascii
            ));
        }
        if lines.is_empty() {
            lines.extend(spans.map(words));
        }
        Bytes {
            header,
            rows: lines.join("\n"),
            shown,
            total,
        }
    }

    pub fn review_tick(&self, position: f64) -> u64 {
        if position >= 1. {
            return u64::MAX;
        }
        let end = self.end(u64::MAX);
        let begin = self.transfers.events.front().map_or(0, |e| e.0).min(end);
        begin + ((end - begin) as f64 * position.max(0.)) as u64
    }

    /// The cursor one window earlier or later, and the newest again at the end.
    pub fn step_review(&self, review: u64, span: f64, later: bool) -> u64 {
        let range = ((span * HZ) as u64).max(1);
        let end = self.end(review);
        if !later {
            return end.saturating_sub(range).max(1);
        }
        let next = end.saturating_add(range);
        if next >= self.end(u64::MAX) {
            u64::MAX
        } else {
            next
        }
    }

    /// Where the cursor at `review` stands on a slider from 0 to 1.
    pub fn review_position(&self, review: u64) -> f64 {
        let end = self.end(u64::MAX);
        let begin = self.transfers.events.front().map_or(0, |e| e.0).min(end);
        if review >= end || end == begin {
            1.
        } else {
            review.saturating_sub(begin) as f64 / (end - begin) as f64
        }
    }

    /// The lanes of the window that ends at `review`. Its cost goes with what
    /// is on screen, not with the length of the history.
    pub fn lanes(&self, review: u64, span: f64, mcu: bool, linux: bool) -> Vec<Lane> {
        let end = self.end(review);
        let range = ((span * HZ) as u64).max(1);
        let start = end.saturating_sub(range);
        let step = (range / MARKS).max(1);
        let gaps: Vec<_> = self
            .transfers
            .gaps
            .iter()
            .filter(|g| g.0 < end && g.1.unwrap_or(end) > start)
            .map(|g| {
                let at = |tick: u64| (tick.clamp(start, end) - start) as f64 / range as f64;
                (at(g.0), at(g.1.unwrap_or(end)))
            })
            .collect();
        self.listed(mcu, linux)
            .map(|i| {
                let channel = &data().channels[i];
                let value = |reply: u64, byte: u64| if channel.reply { reply } else { byte };
                let mut upto = self.transfers.upto(channel.source, end);
                let last = upto
                    .checked_sub(1)
                    .map(|at| self.transfers.of(channel.source, at))
                    // Not one from before an unrecorded span.
                    .filter(|e| {
                        !self
                            .transfers
                            .gaps
                            .iter()
                            .any(|g| g.0 < end && g.1.is_none_or(|to| to > e.0))
                    })
                    .map(|e| value(e.3, e.2));
                let mut markers = Vec::new();
                while upto > 0 {
                    let e = self.transfers.of(channel.source, upto - 1);
                    if e.0 < start {
                        break;
                    }
                    markers.push(((e.0 - start) as f64 / range as f64, value(e.3, e.2)));
                    // Those that share its pixel are passed over.
                    let next = match e.0.checked_sub(step) {
                        Some(tick) => self.transfers.upto(channel.source, tick),
                        None => 0,
                    };
                    upto = next.min(upto - 1);
                }
                Lane {
                    channel: i,
                    name: channel.name(&self.board).unwrap_or_default(),
                    linux: channel.linux,
                    level: channel.level,
                    input: matches!(channel.source, Source::Keys | Source::Bumper),
                    markers,
                    value: last,
                    gaps: gaps.clone(),
                }
            })
            .collect()
    }

    pub fn history_tick(&self, position: f64) -> u64 {
        if position >= 1. {
            return u64::MAX;
        }
        let t = self.motion.stats();
        t.first + (t.last.saturating_sub(t.first) as f64 * position.max(0.)) as u64
    }
}

/// The place a slider points at in a history that grows. The slider says how
/// far along it stands, so the tick is worked out only when it is moved: the
/// same position would otherwise slide on with the run.
pub struct Cursor {
    /// `u64::MAX` for the newest.
    pub tick: u64,
    at: f64,
}

impl Default for Cursor {
    fn default() -> Self {
        Self {
            tick: u64::MAX,
            at: 1.,
        }
    }
}

impl Cursor {
    /// Take up where the slider stands, from 0 to 1.
    pub fn follow(&mut self, at: f64, tick_of: impl FnOnce(f64) -> u64) -> u64 {
        if at != self.at {
            self.at = at;
            self.tick = tick_of(at);
        }
        self.tick
    }
    /// Stand on `tick`, with the slider put at `at`.
    pub fn hold(&mut self, at: f64, tick: u64) {
        *self = Self { tick, at };
    }
}

#[cfg(test)]
mod cursor_tests {
    use super::*;

    #[test]
    fn a_cursor_stays_until_its_slider_moves() {
        let mut cursor = Cursor::default();
        assert_eq!(cursor.follow(1., |_| 7), u64::MAX);
        assert_eq!(cursor.follow(0.5, |_| 100), 100);
        assert_eq!(cursor.follow(0.5, |_| 200), 100);
        cursor.hold(0.25, 40);
        assert_eq!(cursor.follow(0.25, |_| 200), 40);
        assert_eq!(cursor.follow(1., |_| u64::MAX), u64::MAX);
    }
}
