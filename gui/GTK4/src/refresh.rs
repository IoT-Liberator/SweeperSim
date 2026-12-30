// SPDX-License-Identifier: Apache-2.0
//! What the reader chose, as far as a drawing or a text follows it.
use crate::window::Ui;
use crate::State;
use adw::prelude::*;
use gtk::glib::GString;
use sweepersim_gui_shared::refresh::Stands;
use sweepersim_gui_shared::robot_model::Camera;
use sweepersim_gui_shared::scene_view::SceneView;

/// A change of any of these is drawn at once.
#[derive(PartialEq)]
pub(crate) struct Choices {
    version: u64,
    run: Option<Stands>,
    view: SceneView,
    camera: Camera,
    preview: [bool; 3],
    physics_tick: u64,
    analyzer_cursor: u64,
    analyzer_span: u64,
    physics_span: u64,
    channels: (bool, bool, usize, Option<usize>),
    step: u64,
    problem: String,
    drawn: u32,
    meshed: bool,
    dark: bool,
    contrast: bool,
    pages: [Option<GString>; 3],
    narrow: bool,
    inspector: Option<(u32, f64)>,
}

impl Choices {
    pub(crate) fn of(s: &State, ui: &Ui, narrow: bool) -> Self {
        let [main, trace, dock] = ui.visible_pages();
        Self {
            version: s.version,
            run: s.run.as_ref().map(Stands::of),
            view: s.view,
            camera: s.camera,
            preview: [s.preview.enabled[0], s.preview.enabled[1], s.preview.slow],
            physics_tick: s.physics_tick,
            analyzer_cursor: s.analyzer_cursor,
            analyzer_span: s.analyzer_span.to_bits(),
            physics_span: s.physics_span,
            channels: (s.mcu, s.linux, s.bus, s.lane),
            step: s.step,
            problem: s.warning().into_owned(),
            drawn: s.drawn,
            meshed: s.mesh_frames > 0,
            dark: adw::StyleManager::default().is_dark(),
            contrast: adw::StyleManager::default().is_high_contrast(),
            pages: [main, trace, dock],
            narrow,
            inspector: s
                .inspector
                .as_ref()
                .map(|(_, page, seek, _)| (page.selected(), seek.value())),
        }
    }
}
