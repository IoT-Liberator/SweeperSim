// SPDX-License-Identifier: Apache-2.0
//! What a robot's board and parts are called: the channels, the peripherals
//! they belong to and the pin channels.
use crate::abi::{answer, text, Write};
use serde_json::{json, Map, Value};
use std::{
    collections::BTreeMap,
    ffi::{c_char, c_void},
};
use sweepersim_gui_shared::{
    board::Board,
    channels::{self, Source},
};

/// The board as the catalog names it.
pub fn board(names_json: &str) -> Result<Board, String> {
    let names: BTreeMap<String, String> = if names_json.is_empty() {
        BTreeMap::new()
    } else {
        serde_json::from_str(names_json).map_err(|e| e.to_string())?
    };
    Ok(names.into_iter().collect())
}

fn names_of(board: &Board, lidar: bool) -> Value {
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

/// # Safety
/// The arguments are as words.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_words_names_v1(
    board_json: *const c_char,
    lidar: u32,
    out: Option<Write>,
    user: *mut c_void,
) -> i32 {
    // SAFETY: NULL or a string that lasts the call (words.h).
    let names = unsafe { text(board_json) };
    // SAFETY: `out` and `user` are the caller's, as words.h says.
    unsafe { answer(out, user, || Ok(names_of(&board(names)?, lidar != 0))) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_board_names_its_ports_and_a_bare_one_its_parts() {
        let s50 = board(r#"{"imu":"SPI2","console":"USART1"}"#).unwrap();
        let names = names_of(&s50, true);
        assert_eq!(names["channels"]["spi2_mosi"]["title"], "SPI2 MOSI");
        assert_eq!(names["sources"]["4"], "SPI2");
        assert_eq!(names["peripherals"]["usart1"], "USART1");
        let bare = names_of(&board("").unwrap(), false);
        assert!(bare["channels"]["spi2_mosi"]["title"].is_null());
        assert!(bare["channels"]["scanner"]["listed"].is_null());
        assert!(bare["peripherals"]["linux"].is_null());
    }
}
