// SPDX-License-Identifier: Apache-2.0
//! The inspector window and the buttons that open it.

use crate::widgets::{button, bx, label, pad, scroll};
use crate::Shared;
use adw::prelude::*;
use gtk::glib;
use gtk::Orientation::Vertical as V;
use std::rc::Rc;
use sweepersim_gui_shared::{choices, strings as s};

/// The button that shows the inspector at its page `page`.
pub fn inspector_button(
    state: &Shared,
    win: &adw::ApplicationWindow,
    page: &'static str,
) -> gtk::Button {
    let (state, weak) = (state.clone(), win.downgrade());
    button(&s::menu_inspect(), move || {
        if let Some(win) = weak.upgrade() {
            show_inspector(&state, &win, page);
        }
    })
}

/// Show the inspector's window at its page `page`, of data/controls.json.
pub fn show_inspector(st: &Shared, win: &adw::ApplicationWindow, page: &str) {
    let tab = choices::inspector_page(page);
    // Not borrowed while the window is shown.
    let open = st.borrow().inspector.clone();
    if let Some((w, cat, ..)) = open {
        cat.set_selected(tab);
        w.present();
        return;
    }
    let w = adw::Window::builder()
        .transient_for(win)
        .destroy_with_parent(true)
        .title(&s::inspector_title())
        .default_width(550)
        .default_height(530)
        .build();
    let outer = bx(V, 0);
    outer.append(&adw::HeaderBar::new());
    let body = bx(V, 12);
    pad(&body, 18);
    let pages = choices::inspector_pages();
    let pages: Vec<&str> = pages.iter().map(String::as_str).collect();
    let cat = gtk::DropDown::from_strings(&pages);
    cat.set_selected(tab);
    let seek = gtk::Scale::with_range(gtk::Orientation::Horizontal, 0., 1., 0.001);
    seek.set_value(1.);
    seek.update_property(&[gtk::accessible::Property::Label(&s::physics_history())]);
    let info = label("", "monospace");
    info.set_selectable(true);
    info.set_valign(gtk::Align::Start);
    body.append(&cat);
    body.append(&seek);
    body.append(&scroll(&info));
    outer.append(&body);
    w.set_content(Some(&outer));
    let state = Rc::downgrade(st);
    w.connect_close_request(move |_| {
        if let Some(s) = state.upgrade() {
            s.borrow_mut().inspector = None;
        }
        glib::Propagation::Proceed
    });
    w.present();
    st.borrow_mut().inspector = Some((w, cat, seek, info));
}
