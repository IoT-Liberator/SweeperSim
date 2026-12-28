// SPDX-License-Identifier: Apache-2.0
//! The Physics page: the run's physics graphs.

use crate::draw;
use crate::simulation_page::beside;
use crate::widgets::{area, button, bx, combo, slider};
use crate::window::page;
use crate::Shared;
use adw::prelude::*;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::HZ;

pub(crate) struct PhysicsPage {
    /// The page, whose first child holds the robot's column beside it.
    pub(crate) page: gtk::Box,
    pub(crate) seek: gtk::Scale,
}

pub(crate) fn physics_page(
    state: &Shared,
    pages: &adw::ViewStack,
    areas: &mut Vec<gtk::DrawingArea>,
    sidebar: &adw::OverlaySplitView,
) -> PhysicsPage {
    let charts = bx(V, 6);
    let frame = page(pages, "physics", &s::screen_physics());
    frame.append(&beside(sidebar, &charts));
    let history = area(state, &s::physics_history(), |s, e, c, w, h| {
        draw::history(c, e, w, h, s.cursor, s.plot_span)
    });
    areas.push(history.clone());
    history.add_css_class("card");
    charts.append(&history);
    let ch = bx(H, 6);
    ch.append(&combo(
        state,
        &["0.1 s", "0.5 s", "1 s", "5 s", "15 s", "60 s", "120 s"],
        3,
        |s, i| {
            s.plot_span =
                [100, 500, 1000, 5000, 15000, 60000, 120000][i as usize] * (HZ as u64 / 1000)
        },
    ));
    let seek = slider();
    let st = state.clone();
    seek.connect_value_changed(move |v| {
        let mut s = st.borrow_mut();
        s.cursor = s
            .run
            .as_ref()
            .map_or(u64::MAX, |e| e.history_tick(v.value()));
    });
    ch.append(&seek);
    let sk = seek.clone();
    ch.append(&button(&s::model_live(), move || sk.set_value(1.)));
    charts.append(&ch);
    PhysicsPage { page: frame, seek }
}
