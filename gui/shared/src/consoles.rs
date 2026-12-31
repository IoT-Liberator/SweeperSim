// SPDX-License-Identifier: Apache-2.0
//! The two consoles an app shows: the Linux console and the MCU console, put
//! together from the rows of their channels. What the engine itself says stands
//! in the Linux console.
use crate::strings as s;
use std::{borrow::Cow, collections::VecDeque};
use sweepersim_engine::host::{ConsoleRow, PinRow};

/// The lines each console holds.
const LINES: usize = 512;
/// The characters a line shows. An app lays out all the text again whenever some
/// comes, and a map on one line has tens of thousands.
const LINE_CHARS: usize = 200;
/// The bytes kept of a line: enough to tell that it is longer than it shows.
const LINE_BYTES: usize = 4 * (LINE_CHARS + 1);

/// What a console has beyond the lines already had.
pub struct Since {
    /// Lines that have ended since the start.
    pub total: u64,
    /// Those after the lines had that are still kept.
    pub lines: Vec<String>,
    /// The line that has not ended.
    pub waiting: Option<String>,
}

#[derive(Default)]
pub(crate) struct Console {
    ended: VecDeque<String>,
    /// Lines that have ended since the start, kept or not.
    total: u64,
    /// The first bytes of the line that has not ended, a prompt for one.
    waiting: Vec<u8>,
}

fn line(bytes: &[u8]) -> Cow<'_, str> {
    let end = bytes
        .iter()
        .rposition(|b| !matches!(b, b'\r' | b'\n'))
        .map_or(0, |last| last + 1);
    let text = String::from_utf8_lossy(&bytes[..end]);
    if let Some(short) = map_record(&text) {
        return short.into();
    }
    match text.char_indices().nth(LINE_CHARS) {
        Some((cut, _)) => format!("{}…", &text[..cut]).into(),
        None => text,
    }
}

/// A firmware's `@map WIDTH HEIGHT CELL_M X0 Y0 CELLS` line without its cells,
/// which are data for the map view and would fill a console with rows of `?`
/// and `.`: the record's head and how many cells it holds.
fn map_record(text: &str) -> Option<String> {
    let parts: Vec<&str> = text.splitn(7, ' ').collect();
    let ["@map", width, height, cell, x0, y0, _cells] = parts[..] else {
        return None;
    };
    let cells = width
        .parse::<u32>()
        .ok()?
        .checked_mul(height.parse().ok()?)?;
    let cells = s::console_map_cells(cells.into());
    Some(format!("@map {width} {height} {cell} {x0} {y0} ({cells})"))
}

/// How a console's text went on from `old` to `new`: the lines gone at its
/// start, and what came at its end. None if nothing of `old` is left.
pub fn moved_on<'a>(old: &str, new: &'a str) -> Option<(usize, &'a str)> {
    let starts = std::iter::once(0).chain(old.match_indices('\n').map(|(at, _)| at + 1));
    starts
        .enumerate()
        .filter(|&(_, at)| at < old.len())
        .find_map(|(gone, at)| Some((gone, new.strip_prefix(&old[at..])?)))
}

impl Console {
    fn keep(&mut self, line: String) {
        if self.ended.len() >= LINES {
            self.ended.pop_front();
        }
        self.ended.push_back(line);
        self.total += 1;
    }

    fn push(&mut self, bytes: &[u8], ends: bool) {
        let room = LINE_BYTES - self.waiting.len();
        self.waiting
            .extend_from_slice(&bytes[..bytes.len().min(room)]);
        if ends {
            self.keep(line(&self.waiting).into_owned());
            self.waiting.clear();
        }
    }

    /// Take one byte as a terminal does: a full line goes on in the next one.
    fn type_byte(&mut self, byte: u8) {
        // Neither a line's end nor the rest of a character starts a line.
        let starts = !matches!(byte, b'\r' | b'\n' | 0x80..=0xBF);
        if starts && self.waiting.len() >= LINE_CHARS {
            self.push(&[], true);
        }
        self.push(&[byte], byte == b'\n');
    }

    /// The lines, the one that waits for its end last.
    pub(crate) fn lines(&self) -> impl Iterator<Item = Cow<'_, str>> {
        let waiting = (!self.waiting.is_empty()).then(|| line(&self.waiting));
        self.ended
            .iter()
            .map(|line| Cow::from(line.as_str()))
            .chain(waiting)
    }

    pub(crate) fn mark(&self) -> (u64, usize) {
        (self.total, self.waiting.len())
    }

    pub(crate) fn since(&self, after: u64) -> Since {
        let new = self
            .total
            .saturating_sub(after)
            .min(self.ended.len() as u64);
        Since {
            total: self.total,
            lines: self
                .ended
                .iter()
                .skip(self.ended.len() - new as usize)
                .cloned()
                .collect(),
            waiting: (!self.waiting.is_empty()).then(|| line(&self.waiting).into_owned()),
        }
    }

    /// Lines received since the start, the waiting one included.
    pub(crate) fn received(&self) -> u64 {
        self.total + u64::from(!self.waiting.is_empty())
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.ended.is_empty() && self.waiting.is_empty()
    }
}

#[derive(Default)]
pub(crate) struct Consoles {
    pub linux: Console,
    pub mcu: Console,
    /// The engine's line that has not ended: it goes in whole, so that no
    /// line of Linux is broken by it.
    pub said: Vec<u8>,
    /// The channel that feeds `mcu`, as the run names it.
    pub mcu_channel: Option<String>,
    /// The processors of the run's robot, as the catalog lists them.
    pub processors: Vec<String>,
    /// Grows whenever a console's text does.
    pub revision: u64,
}

impl Consoles {
    /// The console fed by the channel `name`: the MCU's by the run's name of
    /// it, the Linux one by every other line of a processor of the robot,
    /// `slot.what`, or of one library that is the whole robot.
    fn of(&mut self, name: &str) -> Option<&mut Console> {
        if self.mcu_channel.as_deref() == Some(name) {
            return Some(&mut self.mcu);
        }
        let slot = name.split_once('.')?.0;
        let ours = slot == "all" || self.processors.iter().any(|p| p == slot);
        ours.then_some(&mut self.linux)
    }

    fn add(&mut self, channel: u32, channels: &[String], what: impl FnOnce(&mut Console)) {
        let name = channels.get(channel as usize).map_or("", String::as_str);
        if let Some(console) = self.of(name) {
            what(console);
            self.revision += 1;
        }
    }

    /// Take console rows; `channels` names their channel ids.
    pub(crate) fn take(&mut self, rows: &[ConsoleRow], channels: &[String]) {
        for row in rows {
            let bytes = &row.bytes[..usize::from(row.length).min(row.bytes.len())];
            let name = channels.get(row.channel as usize);
            if name.is_some_and(|n| n == "engine") {
                self.say(bytes, row.ends != 0);
                continue;
            }
            self.add(row.channel, channels, |console| {
                console.push(bytes, row.ends != 0);
            });
        }
    }

    fn say(&mut self, bytes: &[u8], ends: bool) {
        let room = LINE_BYTES - self.said.len();
        self.said.extend_from_slice(&bytes[..bytes.len().min(room)]);
        if ends {
            self.linux.keep(line(&self.said).into_owned());
            self.said.clear();
            self.revision += 1;
        }
    }

    /// Take the bytes the MCU's console sent, from the pin rows of an MCU
    /// that runs alone.
    pub(crate) fn take_bytes(&mut self, rows: &[PinRow], channels: &[String]) {
        for row in rows {
            let name = channels.get(row.channel as usize);
            if name.is_some() && name == self.mcu_channel.as_ref() {
                self.mcu.type_byte(row.value as u8);
                self.revision += 1;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_console_that_goes_on_keeps_the_lines_it_has() {
        assert_eq!(moved_on("a\nb", "a\nb\nc"), Some((0, "\nc")));
        assert_eq!(moved_on("a\nb\nc", "b\nc\nd"), Some((1, "\nd")));
        assert_eq!(moved_on("a\npro", "a\nprompt"), Some((0, "mpt")));
        assert_eq!(moved_on("a\nb", "x\ny"), None);
        assert_eq!(moved_on("", "a"), None);
        // A full console: of its lines one goes and one comes.
        let full = |from: usize| {
            let lines: Vec<_> = (from..from + LINES).map(|n| n.to_string()).collect();
            lines.join("\n")
        };
        assert_eq!(moved_on(&full(0), &full(1)), Some((1, "\n512")));
    }

    #[test]
    fn a_line_in_parts_comes_whole_and_the_engine_s_does_not_break_it() {
        let row = |channel, text: &[u8], ends| {
            let mut row = ConsoleRow {
                channel,
                length: text.len() as u16,
                ends,
                ..ConsoleRow::default()
            };
            row.bytes[..text.len()].copy_from_slice(text);
            row
        };
        let channels = ["engine", "ap.uart0.tx", "mcu.usart1.tx", "ap.console"].map(String::from);
        let mut consoles = Consoles {
            mcu_channel: Some("mcu.usart1.tx".into()),
            processors: ["ap", "mcu"].map(String::from).to_vec(),
            ..Consoles::default()
        };
        consoles.take(
            &[
                row(1, b"ab", 0),
                row(2, b"m\r", 1),
                row(0, b"x", 1),
                row(1, b"cd", 1),
                row(3, b"k", 1),
            ],
            &channels,
        );
        fn shown(console: &Console) -> Vec<Cow<'_, str>> {
            console.lines().collect()
        }
        assert_eq!(
            (shown(&consoles.linux), shown(&consoles.mcu)),
            (
                vec!["x".into(), "abcd".into(), "k".into()],
                vec!["m".into()]
            )
        );
    }

    #[test]
    fn the_mcu_console_is_the_channel_the_run_names_and_the_rest_the_processors() {
        let row = |channel| ConsoleRow {
            channel,
            length: 1,
            ends: 1,
            ..ConsoleRow::default()
        };
        let channels = [
            "linux.console",
            "linux.radio_link",
            "all.console",
            "other.console",
        ]
        .map(String::from);
        let lengths = |mcu: Option<&str>| {
            let mut consoles = Consoles {
                mcu_channel: mcu.map(String::from),
                processors: vec!["linux".into()],
                ..Consoles::default()
            };
            consoles.take(&[row(0), row(1), row(2), row(3)], &channels);
            (consoles.linux.received(), consoles.mcu.received())
        };
        assert_eq!(lengths(Some("linux.radio_link")), (2, 1));
        assert_eq!(lengths(None), (3, 0));
    }

    #[test]
    fn a_line_too_long_to_show_is_cut_and_the_next_one_is_whole() {
        let shown = |rows: &[(&str, bool)]| {
            let mut console = Console::default();
            for (text, ends) in rows {
                console.push(text.as_bytes(), *ends);
            }
            console.lines().map(Cow::into_owned).collect::<Vec<_>>()
        };
        // Characters are counted, not bytes.
        let fits = "é".repeat(LINE_CHARS);
        assert_eq!(shown(&[(&format!("{fits}\r\n"), true)]), [fits.clone()]);
        assert_eq!(shown(&[(&format!("{fits}é"), true)]), [format!("{fits}…")]);
        // A map comes in many rows, of which only the last one ends.
        let row = "#".repeat(4096);
        let cut = format!("{}…", "#".repeat(LINE_CHARS));
        let rows = [(&*row, false), (&*row, false), (&*row, true), ("$ ", false)];
        assert_eq!(shown(&rows), [cut.clone(), "$ ".into()]);
        // It shows before it has ended, too.
        assert_eq!(shown(&rows[..2]), [cut]);
    }

    #[test]
    fn a_map_is_shown_by_its_size_not_its_cells() {
        let mut console = Console::default();
        let cells = "?".repeat(4096);
        console.push(b"@map 100 100 0.05 -1 -2 ", false);
        console.push(cells.as_bytes(), false);
        // Before it has ended, too.
        let short = format!("@map 100 100 0.05 -1 -2 ({})", s::console_map_cells(10000));
        assert_eq!(console.lines().collect::<Vec<_>>(), [short.as_str()]);
        console.push(cells.as_bytes(), true);
        console.push(b"@map of the hall is ready", true);
        assert_eq!(
            console.lines().collect::<Vec<_>>(),
            [short.as_str(), "@map of the hall is ready"]
        );
    }

    #[test]
    fn the_counter_counts_the_lines_received_not_those_kept() {
        let mut console = Console::default();
        for _ in 0..LINES + 7 {
            console.push(b"x", true);
        }
        console.push(b"$ ", false);
        assert_eq!(console.received(), LINES as u64 + 8);
        assert_eq!(console.lines().count(), LINES + 1);
    }

    #[test]
    fn a_terminal_goes_on_without_line_ends() {
        let shown = |text: &str| {
            let rows: Vec<_> = text
                .bytes()
                .map(|byte| PinRow {
                    value: byte.into(),
                    ..PinRow::default()
                })
                .collect();
            let mut consoles = Consoles {
                mcu_channel: Some("mcu.usart1.tx".into()),
                ..Consoles::default()
            };
            consoles.take_bytes(&rows, &["mcu.usart1.tx".into()]);
            let lines = consoles.mcu.lines().map(Cow::into_owned);
            lines.collect::<Vec<_>>()
        };
        let full = ".".repeat(LINE_CHARS);
        assert_eq!(shown(&format!("{full}{full}now")), [&full, &full, "now"]);
        // A line that just fits is followed by no empty one.
        assert_eq!(shown(&format!("{full}\r\nnow")), [&full, "now"]);
        // No character is cut in two.
        assert_eq!(
            shown(&"é".repeat(LINE_CHARS)).concat(),
            "é".repeat(LINE_CHARS)
        );
    }
}
