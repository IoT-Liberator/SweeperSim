// SPDX-License-Identifier: Apache-2.0
//! What the apps' lists offer and the colours all three share, from `data/`.
use crate::{drawing::Rgb, layers::Layer, strings as s, HZ};
use serde::Deserialize;
use std::sync::OnceLock;

#[derive(Deserialize)]
struct Controls {
    speeds: Vec<f64>,
    speed_labels: Vec<String>,
    inspector_pages: Vec<String>,
    run_step_ns: u64,
    analyzer_spans_ms: Vec<u64>,
    zoom_min: f64,
    zoom_max: f64,
    model_zoom_min: f64,
    model_zoom_max: f64,
    map_modes: Vec<String>,
    scope_ranges_m: Vec<f64>,
    scope_range_m: f64,
    scale_bar_m: Vec<f64>,
    scale_bar_share: f64,
    brush_band_opacity: f32,
    brush_arc_opacity_light: f32,
    brush_arc_width_m: f64,
    brush_arc_spacing_m: f64,
    brush_floorless_cells: String,
}
/// How all three apps mark the floor under the brushes.
pub(crate) struct Brushes {
    /// How much of the floor the main brush's band hides.
    pub band_opacity: f32,
    /// That of the side brush's arcs, over a light floor.
    pub arc_opacity: f32,
    /// The width of a side brush's arc on the floor, m: a weight of ink.
    pub arc_width: f64,
    /// An arc is left out where an older one already is, to this many metres.
    pub arc_spacing: f64,
    /// The cells of a scene's grid that no brush marks: wall and unknown.
    pub floorless: &'static str,
}
pub(crate) fn brushes() -> Brushes {
    let c = controls();
    Brushes {
        band_opacity: c.brush_band_opacity,
        arc_opacity: c.brush_arc_opacity_light,
        arc_width: c.brush_arc_width_m,
        arc_spacing: c.brush_arc_spacing_m,
        floorless: &c.brush_floorless_cells,
    }
}
#[derive(Deserialize)]
struct Layers {
    groups: Vec<Vec<Layer>>,
}
pub(crate) fn layer_groups() -> &'static [Vec<Layer>] {
    static LAYERS: OnceLock<Layers> = OnceLock::new();
    let layers = LAYERS.get_or_init(|| {
        serde_json::from_str(include_str!("../data/layers.json")).expect("data/layers.json")
    });
    &layers.groups
}
#[derive(Deserialize)]
pub(crate) struct Palette {
    pub room_tints_light: Vec<Rgb>,
    pub room_tints_dark: Vec<Rgb>,
    /// The main brush's band and the side brush's arcs: deep over a light
    /// floor, light over a dark one, and apart from every floor by 3:1.
    pub brush_band_light: Rgb,
    pub brush_band_dark: Rgb,
    pub brush_arc_light: Rgb,
    pub brush_arc_dark: Rgb,
    scene_backdrop_light: Rgb,
    scene_backdrop_dark: Rgb,
}
/// What the 3D pictures of the Linux and Windows apps are cleared to.
pub fn scene_backdrop(dark: bool) -> [f32; 4] {
    let palette = palette();
    let rgb = if dark {
        palette.scene_backdrop_dark
    } else {
        palette.scene_backdrop_light
    };
    let [r, g, b] = rgb.map(|c| f32::from(c) / 255.);
    [r, g, b, 1.]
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
/// Where the analyzer's time window and the bench's step stand in their lists
/// when an app starts.
pub const SPAN_AT_START: usize = 2;
pub const STEP_AT_START: usize = 3;
/// The speed multipliers of the speed list.
pub fn speeds() -> &'static [f64] {
    &controls().speeds
}
/// Where 1× stands in the speed list.
pub fn real_time() -> usize {
    speeds()
        .iter()
        .position(|&v| v == 1.)
        .expect("data/controls.json: 1")
}
/// How far one Step takes a run of a whole robot.
pub fn run_step() -> sweepersim_engine::session::VirtualDuration {
    sweepersim_engine::session::VirtualDuration(controls().run_step_ns)
}
/// The analyzer's time windows in seconds.
pub fn span(index: usize) -> f64 {
    let ms = &controls().analyzer_spans_ms;
    ms[index.min(ms.len() - 1)] as f64 / 1000.
}
/// `zoom` held within the range of the scene's zoom.
pub fn zoom(zoom: f64) -> f64 {
    zoom.clamp(controls().zoom_min, controls().zoom_max)
}
/// The scale bar's length in metres for a view `width` wide: the longest step
/// that takes less than its share of it, else the shortest.
pub fn scale_bar(per_metre: f64, width: f64) -> f64 {
    let steps = &controls().scale_bar_m;
    let fits = |&&metres: &&f64| metres * per_metre < width * controls().scale_bar_share;
    *steps
        .iter()
        .find(fits)
        .unwrap_or_else(|| steps.last().expect("data/controls.json: scale_bar_m"))
}
/// The names of the inspector's pages, in their order.
pub fn inspector_pages() -> Vec<String> {
    controls()
        .inspector_pages
        .iter()
        .map(|id| match id.as_str() {
            "chassis" => s::inspector_page_chassis(),
            "motors" => s::inspector_page_motors(),
            "imu" => s::inspector_page_imu(),
            "sensors" => s::inspector_page_sensors(),
            "processors" => s::inspector_page_processors(),
            "power" => s::inspector_page_power(),
            other => panic!("data/controls.json names no inspector page: {other}"),
        })
        .collect()
}

/// The place of the page `id` among them.
pub fn inspector_page(id: &str) -> u32 {
    let at = controls()
        .inspector_pages
        .iter()
        .position(|page| page == id);
    at.expect("a page of data/controls.json") as u32
}

/// The id of the page at `place`; none beyond the last.
pub(crate) fn inspector_page_id(place: u32) -> &'static str {
    let page = controls().inspector_pages.get(place as usize);
    page.map_or("", String::as_str)
}

/// The 3D Model's zoom, within its limits.
pub fn model_zoom(zoom: f64) -> f64 {
    zoom.clamp(controls().model_zoom_min, controls().model_zoom_max)
}
/// The map modes, in the order of `SceneView::map`.
pub fn map_mode_labels() -> Vec<String> {
    let label = |key: &String| match key.as_str() {
        "scene_and_slam" => s::map_scene_and_slam(),
        "title" => s::map_title(),
        "registered" => s::map_registered(),
        "reference_slam" => s::map_reference_slam(),
        other => panic!("data/controls.json: map mode {other}"),
    };
    controls().map_modes.iter().map(label).collect()
}
/// What the map window lists: the modes that draw the map by itself.
pub fn map_window_labels() -> Vec<String> {
    map_mode_labels().split_off(1)
}
/// What the LiDAR scope lists for its ranges.
pub fn lidar_scope_range_labels() -> Vec<String> {
    lidar_scope_ranges()
        .iter()
        .map(|m| format!("{m} m"))
        .collect()
}
/// The LiDAR scope's ranges in metres.
pub fn lidar_scope_ranges() -> &'static [f64] {
    &controls().scope_ranges_m
}
/// Which of them the scope opens with.
pub fn lidar_scope_range_index() -> usize {
    let chosen = controls().scope_range_m;
    let at = lidar_scope_ranges().iter().position(|&m| m == chosen);
    at.expect("data/controls.json: scope_range_m")
}
/// How each speed is written, in every app.
pub fn speed_labels() -> Vec<String> {
    controls().speed_labels.clone()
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
    fn a_scale_bar_takes_less_than_its_share_of_the_view() {
        assert_eq!(scale_bar(100., 1000.), 1.);
        assert_eq!(scale_bar(100., 1200.), 2.);
        assert_eq!(scale_bar(2000., 1000.), 0.05);
    }

    #[test]
    fn the_lists_and_colours_of_data_read() {
        assert_eq!(speed_labels(), ["¼×", "½×", "1×", "2×", "4×"]);
        assert_eq!(speed_labels().len(), speeds().len());
        assert_eq!(
            span_labels(),
            ["1 ms", "5 ms", "20 ms", "100 ms", "1 s", "10 s"]
        );
        assert_eq!(map_mode_labels().len(), 4);
        assert_eq!(lidar_scope_ranges()[lidar_scope_range_index()], 4.);
        assert!((zoom(0.01) - 0.25).abs() < 1e-9 && (zoom(100.) - 24.).abs() < 1e-9);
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
