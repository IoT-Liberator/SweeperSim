// SPDX-License-Identifier: Apache-2.0
//! The analyzer's channels, the peripherals they belong to and the rows of the
//! CPU card, in the order every app shows them. They are data/channels.json,
//! which the macOS app reads too.
use crate::{board::Board, strings as s};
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

/// A row's name: the board's names where it tells them all, else the part.
/// None for a port or bus of a board that does not name it.
fn word(name: &Option<String>, text: &Option<String>, board: &Board) -> Option<String> {
    if let Some(named) = name.as_deref().and_then(|name| board.fill(name)) {
        return Some(named);
    }
    Some(match text.as_deref()? {
        "drdy" => s::analyzer_channel_drdy(),
        "encoder_left" => board.encoder(true),
        "encoder_right" => board.encoder(false),
        "buttons" => s::analyzer_channel_buttons(),
        "bumper" => s::analyzer_channel_bumper(),
        "scanner" if board.get("linux_port").is_some() => s::analyzer_channel_scanner(),
        "scanner" => s::sensor_lidar(),
        "console" => s::panel_mcu_console(),
        "link" => s::mcu_node_link(&s::term_linux_cpu()),
        "imu" => s::sensor_imu(),
        "motors" => s::mcu_node_motors(),
        "lines" => s::mcu_node_lines(),
        "linux_cpu" => s::term_linux_cpu(),
        other => panic!("data/channels.json names no string: {other}"),
    })
}

impl Channel {
    pub fn name(&self, board: &Board) -> Option<String> {
        word(&self.name, &self.text, board)
    }
    /// The name in the list of peripherals; none for the scanner's channel of
    /// a robot without a scanner.
    pub fn listed(&self, board: &Board, lidar: bool) -> Option<String> {
        let fitted = lidar || self.text.as_deref() != Some("scanner");
        self.name(board).filter(|_| fitted)
    }
}
impl Peripheral {
    pub fn name(&self, board: &Board) -> Option<String> {
        word(&self.name, &self.text, board)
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
pub(crate) fn source_name(source: usize, board: &Board) -> String {
    let mut of = data().channels.iter().filter(|c| c.source == source);
    let name = |c: &Channel| c.name(board).unwrap_or_default();
    match (of.next(), of.next()) {
        (Some(one), None) => name(one),
        (Some(first), Some(_)) => name(first)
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
    pub fn name(self, board: &Board) -> Option<String> {
        match self {
            Row::Peripheral(i) => data().peripherals[i].name(board),
            Row::Channel(i) => data().channels[i].name(board),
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

/// Where the row of the peripheral stands that an app opens with: USART2, the
/// line between the MCU and Linux.
pub fn default_row() -> usize {
    let of_link = |row: &Row| matches!(row, Row::Peripheral(_)) && row.peripheral() == "usart2";
    Row::all().iter().position(of_link).unwrap_or_default()
}

/// The name of each row of [`Row::all`]; none where the robot has no such
/// thing to list.
pub fn row_names(board: &Board, lidar: bool) -> Vec<Option<String>> {
    let channel = |c: &Channel| c.listed(board, lidar);
    let name = |row: Row| match row {
        Row::Channel(i) => channel(&data().channels[i]),
        Row::Peripheral(i) => {
            let peripheral = &data().peripherals[i];
            let mut channels = data().channels.iter();
            // The Linux CPU is listed for its channels alone.
            let listed = peripheral.id != "linux"
                || channels.any(|c| c.peripheral == peripheral.id && channel(c).is_some());
            peripheral.name(board).filter(|_| listed)
        }
    };
    Row::all().into_iter().map(name).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_sample_lists_read_as_the_mac_app_lists_them() {
        let sample: serde_json::Value =
            serde_json::from_str(include_str!("../data/board-sample.json")).unwrap();
        for (robot, want) in sample.as_object().unwrap() {
            let robot = crate::catalog::robot(robot).unwrap();
            for key in ["clock", "link_dma"] {
                assert_eq!(robot.board.get(key), want[key].as_str(), "{key}");
            }
            let rows: Vec<Option<String>> = serde_json::from_value(want["rows"].clone()).unwrap();
            let got = row_names(&robot.board, robot.geometry.lidar.is_some());
            assert_eq!(got, rows, "{}", robot.name);
        }
    }

    #[test]
    fn the_apps_open_with_the_line_to_linux() {
        assert_eq!(Row::at(default_row()), Row::Peripheral(1));
    }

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
            // Every channel is a part or a port some board names.
            assert!(channel.source < SOURCES);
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
        let board: Board = [("imu", "SPI2".to_owned())].into_iter().collect();
        assert_eq!(source_name(4, &board), "SPI2");
        assert_eq!(board.fill("{imu} MOSI").as_deref(), Some("SPI2 MOSI"));
        assert_eq!(board.fill("{imu} {link}"), None);
    }
}
