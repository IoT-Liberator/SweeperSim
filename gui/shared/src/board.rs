// SPDX-License-Identifier: Apache-2.0
//! The names of the ports, buses and timers of a robot's board, as the
//! engine's catalog gives them. A view writes a name only where the board has
//! one, and says the part otherwise. The Mac app does the same
//! (`session/BoardNames.swift`).
use crate::strings as s;
use std::collections::BTreeMap;

#[derive(Clone, Default)]
pub struct Board(BTreeMap<String, String>);

impl<K: Into<String>> FromIterator<(K, String)> for Board {
    fn from_iter<T: IntoIterator<Item = (K, String)>>(names: T) -> Self {
        Self(names.into_iter().map(|(k, v)| (k.into(), v)).collect())
    }
}

impl Board {
    pub fn get(&self, key: &str) -> Option<&str> {
        self.0.get(key).map(String::as_str)
    }

    /// `template` with a name for each `{word}`; none where one is not told.
    pub fn fill(&self, template: &str) -> Option<String> {
        let mut parts = template.split('{');
        let mut out = parts.next()?.to_owned();
        for part in parts {
            let (key, after) = part.split_once('}')?;
            out += self.get(key)?;
            out += after;
        }
        Some(out)
    }

    /// The wheel encoder of one side, by its pin where that is told.
    pub fn encoder(&self, left: bool) -> String {
        match self.get(if left {
            "left_encoder"
        } else {
            "right_encoder"
        }) {
            Some(pin) if left => s::analyzer_channel_encoder_left(pin),
            Some(pin) => s::analyzer_channel_encoder_right(pin),
            None if left => s::analyzer_channel_left_encoder(),
            None => s::analyzer_channel_right_encoder(),
        }
    }

    /// The title of the IMU's box and rows.
    pub fn imu_title(&self) -> String {
        match self.get("imu_maker") {
            Some(maker) => s::mcu_node_imu_of(maker),
            None => s::sensor_imu(),
        }
    }
}
