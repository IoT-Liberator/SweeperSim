// SPDX-License-Identifier: Apache-2.0
//! The Physics page: the run's physics graphs.

use crate::draw;
use crate::simulation_page::beside;
use crate::widgets::{area, button, bx, combo, slider, strs};
use crate::window::page;
use crate::Shared;
use adw::prelude::*;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{drawing, physics};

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
        draw::physics(c, e, w, h, s.physics_tick, s.physics_span)
    });
    areas.push(history.clone());
    // The lanes fill the page, and scroll where they would get too low.
    history.set_height_request(drawing::physics_height() as i32);
    let lanes = gtk::ScrolledWindow::builder()
        .hscrollbar_policy(gtk::PolicyType::Never)
        .vexpand(true)
        .child(&history)
        .build();
    lanes.add_css_class("card");
    charts.append(&lanes);
    let ch = bx(H, 6);
    ch.append(&combo(
        state,
        &strs(&physics::span_labels()),
        physics::default_span() as u32,
        |s, i| s.physics_span = physics::span_ticks(i as usize),
    ));
    let seek = slider();
    let st = state.clone();
    seek.connect_value_changed(move |v| {
        let mut s = st.borrow_mut();
        s.physics_tick = s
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
