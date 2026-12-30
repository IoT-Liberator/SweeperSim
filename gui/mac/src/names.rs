// SPDX-License-Identifier: Apache-2.0
//! What a robot's board and parts are called: the channels, the peripherals
//! they belong to and the pin channels.
use serde_json::{json, Map, Value};
use sweepersim_gui_shared::{
    board::Board,
    channels::{self, Source},
};

pub fn names_of(board: &Board, lidar: bool) -> Value {
    let data = channels::data();
    let channels: Map<String, Value> = data
        .channels
        .iter()
        .map(|c| {
            let said = json!({"title": c.name(board), "listed": c.listed(board, lidar)});
            (c.id.clone(), said)
        })
        .collect();
    let rows = channels::Row::all()
        .into_iter()
        .zip(channels::row_names(board, lidar));
    let peripherals: Map<String, Value> = rows
        .filter_map(|(row, name)| match row {
            channels::Row::Peripheral(_) => Some((row.peripheral().to_owned(), json!(name))),
            channels::Row::Channel(_) => None,
        })
        .collect();
    let sources: Map<String, Value> = Source::ALL
        .into_iter()
        .map(|source| {
            let number = (source as usize).to_string();
            (number, json!(channels::source_name(source, board)))
        })
        .collect();
    json!({"channels": channels, "peripherals": peripherals, "sources": sources})
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_board_names_its_ports_and_a_bare_one_its_parts() {
        let board = |names: &[(&str, &str)]| -> Board {
            let names = names.iter();
            names.map(|&(k, v)| (k.to_owned(), v.to_owned())).collect()
        };
        let s50 = board(&[("imu", "SPI2"), ("console", "USART1")]);
        let names = names_of(&s50, true);
        assert_eq!(names["channels"]["spi2_mosi"]["title"], "SPI2 MOSI");
        assert_eq!(names["sources"]["4"], "SPI2");
        assert_eq!(names["peripherals"]["usart1"], "USART1");
        let bare = names_of(&board(&[]), false);
        assert!(bare["channels"]["spi2_mosi"]["title"].is_null());
        assert!(bare["channels"]["scanner"]["listed"].is_null());
        assert!(bare["peripherals"]["linux"].is_null());
    }
}
