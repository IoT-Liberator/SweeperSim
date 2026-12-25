// SPDX-License-Identifier: Apache-2.0
//! The two consoles an app shows: the Linux console and the MCU's service
//! terminal, put together from the console rows.
use std::collections::{BTreeMap, VecDeque};
use sweepersim_engine::host::ConsoleRow;

/// The lines each console holds.
const LINES: usize = 500;

#[derive(Default)]
pub(crate) struct Consoles {
    pub linux: VecDeque<String>,
    pub stm: VecDeque<String>,
    /// Lines the two consoles have been given, also those they dropped.
    pub printed: u64,
    /// The bytes of a line that goes on, by channel.
    partial: BTreeMap<u32, Vec<u8>>,
}

impl Consoles {
    /// `channels` names the channel ids of the rows.
    pub(crate) fn take(&mut self, rows: &[ConsoleRow], channels: &[String]) {
        for row in rows {
            let name = channels
                .get(row.channel as usize)
                .map_or("", String::as_str);
            let lines = if name.ends_with(".uart0.tx") {
                &mut self.linux
            } else if name.ends_with(".usart1.tx") {
                &mut self.stm
            } else {
                continue;
            };
            let held = self.partial.entry(row.channel).or_default();
            held.extend_from_slice(&row.bytes[..usize::from(row.length).min(row.bytes.len())]);
            if row.ends == 0 {
                continue;
            }
            let line = String::from_utf8_lossy(held)
                .trim_end_matches(['\r', '\n'])
                .to_owned();
            held.clear();
            if lines.len() >= LINES {
                lines.pop_front();
            }
            lines.push_back(line);
            self.printed += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_long_line_comes_whole_and_others_do_not_show() {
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
        let channels = ["engine", "ap.uart0.tx", "mcu.usart1.tx"].map(String::from);
        let mut consoles = Consoles::default();
        consoles.take(
            &[
                row(1, b"ab", 0),
                row(2, b"m\r", 1),
                row(0, b"x", 1),
                row(1, b"cd", 1),
            ],
            &channels,
        );
        assert_eq!(
            (consoles.linux, consoles.stm, consoles.printed),
            (["abcd".to_owned()].into(), ["m".to_owned()].into(), 2)
        );
    }
}
