// SPDX-License-Identifier: Apache-2.0
//! What the apps' lists offer and the colours all three share, from `data/`.
use crate::{diagrams::Rgb, strings as s, HZ};
use serde::Deserialize;
use std::sync::OnceLock;

#[derive(Deserialize)]
struct Controls {
    speeds: Vec<f64>,
    analyzer_spans_ms: Vec<u64>,
}
#[derive(Deserialize)]
pub(crate) struct Palette {
    pub room_tints_light: Vec<Rgb>,
    pub room_tints_dark: Vec<Rgb>,
}
fn controls() -> &'static Controls {
    static CONTROLS: OnceLock<Controls> = OnceLock::new();
    CONTROLS.get_or_init(|| {
        serde_json::from_str(include_str!("../data/controls.json")).expect("data/controls.json")
    })
}
pub(crate) fn palette() -> &'static Palette {
    static PALETTE: OnceLock<Palette> = OnceLock::new();
    PALETTE.get_or_init(|| {
        serde_json::from_str(include_str!("../data/palette.json")).expect("data/palette.json")
    })
}
/// Bench step sizes in MCU ticks: one instruction up to 200 ms.
pub const STEPS: [u64; 6] = [1, 72, 7200, 72_000, 720_000, 14_400_000];
/// The speed multipliers of the speed list.
pub fn speeds() -> &'static [f64] {
    &controls().speeds
}
/// The analyzer's time windows in seconds.
pub fn span(index: usize) -> f64 {
    let ms = &controls().analyzer_spans_ms;
    ms[index.min(ms.len() - 1)] as f64 / 1000.
}
pub fn speed_labels() -> Vec<String> {
    let label = |&v: &f64| match v {
        0.25 => "¼×".into(),
        0.5 => "½×".into(),
        _ => format!("{v}×"),
    };
    speeds().iter().map(label).collect()
}
pub fn span_labels() -> Vec<String> {
    let label = |&ms: &u64| match ms {
        1000.. => format!("{} s", ms / 1000),
        _ => format!("{ms} ms"),
    };
    controls().analyzer_spans_ms.iter().map(label).collect()
}
pub fn step_labels() -> Vec<String> {
    let per_ms = HZ as u64 / 1000;
    let label = |&ticks: &u64| {
        if ticks == 1 {
            s::bench_one_instruction()
        } else if ticks < per_ms {
            format!("{} µs", ticks * 1000 / per_ms)
        } else {
            format!("{} ms", ticks / per_ms)
        }
    };
    STEPS.iter().map(label).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_lists_and_colours_of_data_read() {
        assert_eq!(speed_labels(), ["¼×", "½×", "1×", "2×", "4×"]);
        assert_eq!(
            span_labels(),
            ["1 ms", "5 ms", "20 ms", "100 ms", "1 s", "10 s"]
        );
        assert_eq!(
            step_labels()[1..],
            ["1 µs", "100 µs", "1 ms", "10 ms", "200 ms"]
        );
        assert_eq!(
            palette().room_tints_light.len(),
            palette().room_tints_dark.len()
        );
    }
}
