// SPDX-License-Identifier: Apache-2.0
//! The inspector window and the buttons that open it.

use crate::widgets::{button, bx, label, pad, scroll};
use crate::Shared;
use adw::prelude::*;
use gtk::glib;
use gtk::Orientation::Vertical as V;
use std::rc::Rc;
use sweepersim_gui_shared::strings as s;

pub fn inspector_action(state: &Shared, win: &adw::ApplicationWindow) -> gtk::Button {
    inspector_tab(state, win, 0)
}

pub fn inspector_tab(state: &Shared, win: &adw::ApplicationWindow, tab: u32) -> gtk::Button {
    let weak = win.downgrade();
    let st = state.clone();
    button(&s::menu_inspect(), move || {
        let Some(win) = weak.upgrade() else { return };
        if let Some((w, cat, _)) = &st.borrow().inspector {
            cat.set_selected(tab);
            w.present();
            return;
        }
        let w = adw::Window::builder()
            .transient_for(&win)
            .destroy_with_parent(true)
            .title(&s::inspector_title())
            .default_width(550)
            .default_height(530)
            .build();
        let outer = bx(V, 0);
        outer.append(&adw::HeaderBar::new());
        let body = bx(V, 12);
        pad(&body, 18);
        let cat = gtk::DropDown::from_strings(&[
            &s::inspector_page_chassis(),
            &s::inspector_page_motors(),
            &s::inspector_page_imu(),
            &s::inspector_page_sensors(),
            &s::inspector_page_processors(),
            &s::inspector_page_power(),
        ]);
        cat.set_selected(tab);
        let info = label("", "monospace");
        info.set_selectable(true);
        info.set_valign(gtk::Align::Start);
        body.append(&cat);
        body.append(&scroll(&info));
        outer.append(&body);
        w.set_content(Some(&outer));
        let state = Rc::downgrade(&st);
        w.connect_close_request(move |_| {
            if let Some(s) = state.upgrade() {
                s.borrow_mut().inspector = None;
            }
            glib::Propagation::Proceed
        });
        w.present();
        st.borrow_mut().inspector = Some((w, cat, info));
    })
}
