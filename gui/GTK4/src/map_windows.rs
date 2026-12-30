// SPDX-License-Identifier: Apache-2.0
//! The window of the robot's map and that of the LiDAR scope.

use crate::draw;
use crate::widgets::{button, bx, combo, label, pad};
use crate::Shared;
use adw::prelude::*;
use gtk::glib;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use sweepersim_gui_shared::choices;
use sweepersim_gui_shared::refresh::{Shown, NUMBERS};
use sweepersim_gui_shared::scene_view::SceneView;
use sweepersim_gui_shared::strings as s;

/// The map choice and the scope windows, in the scene's options; returns what
/// of them shows the robot's own map.
pub(crate) fn scope_controls(
    state: &Shared,
    win: &adw::ApplicationWindow,
    extra: &gtk::Box,
) -> [gtk::Widget; 2] {
    let maps = choices::map_mode_labels();
    let maps: Vec<&str> = maps.iter().map(String::as_str).collect();
    let mode = combo(state, &maps, 0, |s, i| s.view.map = i);
    extra.append(&mode);
    let scopes = bx(H, 6);
    let [map, _] = [(&s::map_window(), false), (&s::map_scope(), true)].map(|(name, laser)| {
        let b = scope_button(state, win, name, laser);
        b.set_hexpand(true);
        scopes.append(&b);
        b
    });
    extra.append(&scopes);
    [mode.upcast(), map.upcast()]
}

pub fn scope_button(
    st: &Shared,
    win: &adw::ApplicationWindow,
    name: &str,
    laser: bool,
) -> gtk::Button {
    let name = name.to_owned();
    let win = win.downgrade();
    let state = st.clone();
    let window = glib::WeakRef::<adw::Window>::new();
    button(&name.clone(), move || {
        if let Some(w) = window.upgrade() {
            w.present();
            return;
        }
        let Some(parent) = win.upgrade() else { return };
        let w = adw::Window::builder()
            .transient_for(&parent)
            .destroy_with_parent(true)
            .title(&name)
            .default_width(760)
            .default_height(610)
            .build();
        window.set(Some(&w));
        let content = bx(V, 3);
        let bar = adw::HeaderBar::new();
        let labels: Vec<String> = if laser {
            let ranges = choices::scope_ranges().iter();
            ranges.map(|m| format!("{m} m")).collect()
        } else {
            choices::map_mode_labels().split_off(1)
        };
        let modes: Vec<&str> = labels.iter().map(String::as_str).collect();
        let mode = gtk::DropDown::from_strings(&modes);
        if laser {
            mode.set_selected(choices::scope_range_index() as u32);
        }
        bar.set_title_widget(Some(&mode));
        content.append(&bar);
        let area = gtk::DrawingArea::builder()
            .hexpand(true)
            .vexpand(true)
            .build();
        let st = state.clone();
        let view = mode.clone();
        area.set_draw_func(move |_, c, width, height| {
            let st = st.borrow();
            let Some(e) = st.run.as_ref() else { return };
            let (w, h) = (width as f64, height as f64);
            if laser {
                let range = choices::scope_ranges()[view.selected() as usize];
                draw::laser(c, e, w, h, range);
            } else {
                draw::scene(
                    c,
                    e,
                    SceneView {
                        map: view.selected() + 1,
                        rays: false,
                        map_summary: false,
                        ..SceneView::default()
                    },
                    w,
                    h,
                    false,
                );
            }
        });
        content.append(&area);
        let label = label("", "caption");
        pad(&label, 8);
        content.append(&label);
        w.set_content(Some(&content));
        let a = area.downgrade();
        let st = state.clone();
        let mut drawn = None;
        glib::timeout_add_local(NUMBERS, move || {
            let Some(area) = a.upgrade() else {
                return glib::ControlFlow::Break;
            };
            if area.is_mapped() {
                let mut ui = st.borrow_mut();
                let version = ui.version;
                if let Some(e) = &mut ui.run {
                    if !laser && mode.selected() == 2 {
                        e.request_reference();
                    }
                    let shown = Some((version, mode.selected(), Shown::of(e)));
                    if drawn != shown {
                        drawn = shown;
                        label.set_label(&e.scope_summary(laser));
                        area.queue_draw();
                    }
                }
            }
            glib::ControlFlow::Continue
        });
        w.present();
    })
}
