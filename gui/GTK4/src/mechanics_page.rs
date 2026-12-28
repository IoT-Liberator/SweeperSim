// SPDX-License-Identifier: Apache-2.0
//! The Mechanics page: the 3D model and the physics history.

use crate::draw;
use crate::inspector::inspector_action;
use crate::renderer::gl_area;
use crate::simulation_page::beside;
use crate::widgets::{
    action, area, button, bx, check_button, combo, flex, gestures, label, slider,
};
use crate::window::page;
use crate::{Shared, State};
use adw::prelude::*;
use gtk::gdk;
use gtk::glib;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use sweepersim_gui_shared::robot_model::ROBOTS;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::HZ;

pub(crate) struct Mechanics {
    /// The page, whose first child holds the robot's column beside it.
    pub(crate) page: gtk::Box,
    pub(crate) stage: gtk::GLArea,
    pub(crate) seek: gtk::Scale,
    pub(crate) models: Choice,
    pub(crate) plate: gtk::Button,
    pub(crate) rollers: gtk::Box,
    pub(crate) caption: gtk::Label,
}

/// The Mechanics page: the 3D model and the physics history.
pub(crate) fn mechanics_page(
    state: &Shared,
    win: &adw::ApplicationWindow,
    pages: &adw::ViewStack,
    areas: &mut Vec<gtk::DrawingArea>,
    sidebar: &adw::OverlaySplitView,
) -> Mechanics {
    let mech = bx(V, 6);
    let frame = page(pages, "mechanics", &s::screen_mechanics());
    frame.append(&beside(sidebar, &mech));
    let stack = gtk::Stack::builder()
        .vexpand(true)
        .hhomogeneous(false)
        .vhomogeneous(false)
        .build();
    let stage = gl_area(state, false);
    stage.set_tooltip_text(Some(&s::view_hint_fit()));
    gestures(state, &stage, true);
    let stage_shell = bx(V, 6);
    stage_shell.append(&stage);
    stack.add_titled(&stage_shell, Some("model"), "3D model");
    let charts = bx(V, 6);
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
    ch.append(&button(&s::mech_live(), move || sk.set_value(1.)));
    charts.append(&ch);
    stack.add_titled(&charts, Some("plots"), &s::screen_physics());
    let tools = bx(H, 8);
    let models = Choice::new(
        &std::iter::once(s::mech_follow().as_str())
            .chain(ROBOTS.iter().map(|r| r.title))
            .collect::<Vec<_>>(),
        0,
        state,
        |s, i| {
            s.camera.model = std::iter::once(0)
                .chain(ROBOTS.iter().map(|r| r.id))
                .nth(i)
                .unwrap_or(0);
            s.camera.plate = false;
            s.preview.reset();
            s.camera.zoom = 1.;
        },
    );
    tools.append(&models.button);
    tools.append(&flex());
    tools.append(&gtk::StackSwitcher::builder().stack(&stack).build());
    mech.append(&tools);
    let under = gtk::Overlay::builder().vexpand(true).child(&stack).build();
    under.add_overlay(&models.panel);
    mech.append(&under);
    let bar = bx(H, 4);
    bar.append(&action(state, &s::view_top(), |s| s.camera.preset(1)));
    bar.append(&action(state, &s::mech_underside(), |s| s.camera.preset(2)));
    let plate = action(state, &s::mech_label(), |s| s.camera.preset(3));
    bar.append(&plate);
    bar.append(&inspector_action(state, win));
    bar.append(&flex());
    let rollers = bx(H, 2);
    rollers.append(&check_button(
        state,
        &s::layer_main_brush(),
        true,
        |s, b| s.preview.enabled[0] = b,
    ));
    rollers.append(&check_button(state, &s::mech_side(), true, |s, b| {
        s.preview.enabled[1] = b
    }));
    rollers.append(&check_button(state, "0.1×", false, |s, b| {
        s.preview.slow = b
    }));
    bar.append(&rollers);
    bar.append(&action(state, "−", |s| s.camera.scale(0.8)));
    bar.append(&action(state, &s::view_fit_short(), |s| s.camera.preset(0)));
    bar.append(&action(state, "+", |s| s.camera.scale(1.25)));
    stage_shell.append(&bar);
    let caption = label("", "caption");
    stage_shell.append(&caption);
    Mechanics {
        page: frame,
        stage,
        seek,
        models,
        plate,
        rollers,
        caption,
    }
}

#[derive(Clone)]
pub struct Choice {
    pub button: gtk::ToggleButton,
    pub panel: gtk::Box,
    pub rows: Vec<gtk::Button>,
}

impl Choice {
    pub fn new(
        names: &[&str],
        selected: usize,
        state: &Shared,
        change: fn(&mut State, usize),
    ) -> Self {
        let b = gtk::ToggleButton::with_label(&format!("{}  ▾", names[selected]));
        b.set_width_request(210);
        let list = bx(V, 0);
        list.set_halign(gtk::Align::Start);
        list.set_valign(gtk::Align::Start);
        list.set_width_request(210);
        list.add_css_class("card");
        list.set_visible(false);
        let mut rows = vec![];
        for (i, name) in names.iter().enumerate() {
            let text = format!("{name}  ▾");
            let weak = b.downgrade();
            let st = state.clone();
            let row = button(name, move || {
                if let Some(b) = weak.upgrade() {
                    b.set_active(false);
                    b.set_label(&text);
                    b.grab_focus();
                }
                change(&mut st.borrow_mut(), i);
            });
            row.set_hexpand(true);
            list.append(&row);
            rows.push(row);
        }
        let panel = list.clone();
        b.connect_toggled(move |b| {
            panel.set_visible(b.is_active());
            if b.is_active() {
                panel.child_focus(gtk::DirectionType::TabForward);
            }
        });
        let key = gtk::EventControllerKey::new();
        let weak = b.downgrade();
        key.connect_key_pressed(move |_, k, _, _| {
            if k == gdk::Key::Escape {
                if let Some(b) = weak.upgrade() {
                    b.set_active(false);
                    b.grab_focus();
                }
                glib::Propagation::Stop
            } else {
                glib::Propagation::Proceed
            }
        });
        list.add_controller(key);
        Self {
            button: b,
            panel: list,
            rows,
        }
    }
}
