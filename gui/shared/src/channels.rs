// SPDX-License-Identifier: Apache-2.0
//! The analyzer's channels, the peripherals they belong to and the rows of the
//! CPU card, in the order every app shows them. They are data/channels.json,
//! which the macOS app reads too.
use crate::strings as s;
use serde::Deserialize;
use std::sync::OnceLock;

/// The pin channels of the engine that are drawn, and the number 0 of none.
pub(crate) const SOURCES: usize = 13;

#[derive(Deserialize)]
pub struct Data {
    pub channels: Vec<Channel>,
    pub peripherals: Vec<Peripheral>,
    pub cpu: Vec<String>,
    pub registers: Vec<String>,
}

/// One channel of the analyzer and of the list of peripherals.
#[derive(Deserialize)]
pub struct Channel {
    pub id: String,
    name: Option<String>,
    text: Option<String>,
    /// The engine's pin channel; MOSI and MISO are the two bytes of one.
    pub source: usize,
    #[serde(default)]
    pub reply: bool,
    /// A line that is high or low, not bytes.
    #[serde(default)]
    pub level: bool,
    #[serde(default)]
    pub linux: bool,
    pub peripheral: String,
}

#[derive(Deserialize)]
pub struct Peripheral {
    pub id: String,
    name: Option<String>,
    text: Option<String>,
}

fn word(name: &Option<String>, text: &Option<String>) -> String {
    match (name, text.as_deref()) {
        (Some(name), _) => name.clone(),
        (_, Some("drdy")) => s::analyzer_channel_drdy(),
        (_, Some("encoder_left")) => s::analyzer_channel_encoder_left(),
        (_, Some("encoder_right")) => s::analyzer_channel_encoder_right(),
        (_, Some("buttons")) => s::analyzer_channel_buttons(),
        (_, Some("bumper")) => s::analyzer_channel_bumper(),
        (_, Some("scanner")) => s::analyzer_channel_scanner(),
        (_, Some("linux_cpu")) => s::term_linux_cpu(),
        _ => panic!("data/channels.json names no string: {text:?}"),
    }
}

impl Channel {
    pub fn name(&self) -> String {
        word(&self.name, &self.text)
    }
}
impl Peripheral {
    pub fn name(&self) -> String {
        word(&self.name, &self.text)
    }
}

pub fn data() -> &'static Data {
    static DATA: OnceLock<Data> = OnceLock::new();
    DATA.get_or_init(|| {
        serde_json::from_str(include_str!("../data/channels.json")).expect("data/channels.json")
    })
}

/// The name of an engine's pin channel, where one row holds what two channels
/// show: that of the peripheral's bus.
pub(crate) fn source_name(source: usize) -> String {
    let mut of = data().channels.iter().filter(|c| c.source == source);
    match (of.next(), of.next()) {
        (Some(one), None) => one.name(),
        (Some(first), Some(_)) => first
            .name()
            .split_whitespace()
            .next()
            .unwrap_or_default()
            .to_owned(),
        _ => String::new(),
    }
}

/// A row of the list of peripherals: a peripheral, or one of its channels.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Row {
    Peripheral(usize),
    Channel(usize),
}

impl Row {
    /// Every row, each peripheral before its channels.
    pub fn all() -> Vec<Row> {
        let data = data();
        let mut rows = Vec::new();
        for (at, peripheral) in data.peripherals.iter().enumerate() {
            rows.push(Row::Peripheral(at));
            let channels = data.channels.iter().enumerate();
            rows.extend(
                channels
                    .filter(|(_, c)| c.peripheral == peripheral.id)
                    .map(|(i, _)| Row::Channel(i)),
            );
        }
        rows
    }
    /// The row at `index`, the last one beyond the end.
    pub fn at(index: usize) -> Row {
        let rows = Row::all();
        rows[index.min(rows.len() - 1)]
    }
    pub fn name(self) -> String {
        match self {
            Row::Peripheral(i) => data().peripherals[i].name(),
            Row::Channel(i) => data().channels[i].name(),
        }
    }
    /// The id of the peripheral the row is, or belongs to.
    pub fn peripheral(self) -> &'static str {
        match self {
            Row::Peripheral(i) => &data().peripherals[i].id,
            Row::Channel(i) => &data().channels[i].peripheral,
        }
    }
    /// The engine's pin channels the row stands for.
    pub fn sources(self) -> Vec<usize> {
        match self {
            Row::Channel(i) => vec![data().channels[i].source],
            Row::Peripheral(i) => {
                let id = &data().peripherals[i].id;
                let channels = data().channels.iter();
                let mut sources: Vec<_> = channels
                    .filter(|c| &c.peripheral == id)
                    .map(|c| c.source)
                    .collect();
                sources.dedup();
                sources
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_channel_stands_once_and_on_its_own() {
        let ids: Vec<_> = data().channels.iter().map(|c| c.id.as_str()).collect();
        assert_eq!(
            ids,
            [
                "usart1_tx",
                "usart2_tx",
                "usart2_rx",
                "spi2_mosi",
                "spi2_miso",
                "imu_drdy",
                "encoder_left",
                "encoder_right",
                "keys",
                "bumper",
                "uart0_tx",
                "uart0_rx",
                "scanner"
            ]
        );
        for channel in &data().channels {
            assert!(!channel.name().is_empty() && channel.source < SOURCES);
            let listed = data()
                .peripherals
                .iter()
                .any(|p| p.id == channel.peripheral);
            assert!(listed, "{}", channel.id);
        }
        let channels = Row::all()
            .into_iter()
            .filter(|row| matches!(row, Row::Channel(_)));
        assert_eq!(channels.count(), ids.len());
        assert_eq!(source_name(4), "SPI2");
    }
}
