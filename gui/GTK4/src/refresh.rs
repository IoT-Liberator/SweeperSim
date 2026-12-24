// SPDX-License-Identifier: Apache-2.0
//! What the reader chose, as far as a drawing or a text follows it.
use crate::window::Ui;
use crate::State;
use adw::prelude::*;
use gtk::glib::GString;
use sweepersim_gui_shared::robot_model::Camera;
use sweepersim_gui_shared::scene_view::SceneView;

/// A change of any of these is drawn at once.
#[derive(PartialEq)]
pub(crate) struct Choices {
    version: u64,
    /// Running, paused and the exit status.
    run: Option<(bool, bool, Option<i32>)>,
    view: SceneView,
    camera: Camera,
    preview: [bool; 3],
    cursor: u64,
    review: u64,
    span: u64,
    plot_span: u64,
    channels: (bool, bool, usize),
    step: u64,
    problem: String,
    drawn: u32,
    meshed: bool,
    dark: bool,
    pages: [Option<GString>; 3],
    narrow: bool,
    inspector: Option<u32>,
}

impl Choices {
    pub(crate) fn of(s: &State, ui: &Ui, narrow: bool) -> Self {
        let [main, trace, dock] = ui.visible_pages();
        Self {
            version: s.version,
            run: s.run.as_ref().map(|e| (e.running(), e.paused, e.status)),
            view: s.view,
            camera: s.camera,
            preview: [s.preview.enabled[0], s.preview.enabled[1], s.preview.slow],
            cursor: s.cursor,
            review: s.review,
            span: s.span.to_bits(),
            plot_span: s.plot_span,
            channels: (s.mcu, s.linux, s.bus),
            step: s.step,
            problem: s.problem.clone(),
            drawn: s.drawn,
            meshed: s.mesh_frames > 0,
            dark: adw::StyleManager::default().is_dark(),
            pages: [main, trace, dock],
            narrow,
            inspector: s.inspector.as_ref().map(|(_, page, _)| page.selected()),
        }
    }
}
