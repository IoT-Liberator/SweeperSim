// SPDX-License-Identifier: Apache-2.0
//! The comparison of the robot's map with the scene: three panes, their
//! legend and what the fit says.

use crate::draw;
use crate::widgets::{area, bx, label, pad};
use crate::Shared;
use adw::prelude::*;
use gtk::glib;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use sweepersim_gui_shared::reference::Reference;
use sweepersim_gui_shared::refresh::{Shown, NUMBERS};
use sweepersim_gui_shared::strings as s;

pub(crate) fn present(state: &Shared, parent: &impl IsA<gtk::Widget>) {
    let dialog = adw::Dialog::builder()
        .title(s::map_compare_title())
        .content_width(1180)
        .content_height(560)
        .build();
    let content = bx(V, 10);
    pad(&content, 16);
    let figures = label("", "caption");
    figures.add_css_class("numeric");
    figures.set_halign(gtk::Align::End);
    content.append(&figures);
    let panes = bx(H, 12);
    panes.set_homogeneous(true);
    let names = [
        s::map_pane_true(),
        s::map_pane_believed(),
        s::map_pane_over(),
    ];
    let mut areas = Vec::new();
    for (pane, name) in names.iter().enumerate() {
        let column = bx(V, 6);
        let heading = label(name, "heading");
        heading.set_wrap(true);
        column.append(&heading);
        let map = area(state, name, move |_, e, c, w, h| {
            draw::compare(c, e, pane, w, h)
        });
        map.add_css_class("card");
        map.set_overflow(gtk::Overflow::Hidden);
        column.append(&map);
        panes.append(&column);
        areas.push(map);
    }
    content.append(&panes);
    let legend = area(state, &s::map_compare_title(), |_, e, c, w, h| {
        draw::compare_legend(c, e, w, h)
    });
    legend.set_tooltip_text(None);
    legend.set_vexpand(false);
    legend.set_content_height(44);
    content.append(&legend);
    let [alignment, orientation] = [(), ()].map(|()| {
        let line = label("", "caption");
        line.add_css_class("secondary");
        line.add_css_class("numeric");
        line.set_wrap(true);
        content.append(&line);
        line
    });
    let view = adw::ToolbarView::new();
    view.add_top_bar(&adw::HeaderBar::new());
    view.set_content(Some(&content));
    dialog.set_child(Some(&view));

    let state = state.clone();
    let shown_in = dialog.downgrade();
    let mut drawn = None;
    let mut update = move || {
        let mut ui = state.borrow_mut();
        let version = ui.version;
        let Some(e) = &mut ui.run else { return };
        // A scene drawn from a mesh is compared with the ideal scan of it.
        let ideal = e.scene.mesh.is_some();
        if ideal {
            e.request_reference();
        }
        let scanned = ideal && matches!(e.reference, Reference::Ready(_));
        let now = Some((version, Shown::of(e), e.map.revision, scanned));
        if drawn == now {
            return;
        }
        drawn = now;
        figures.set_label(&e.map_line());
        alignment.set_label(&e.map_alignment());
        let mut lines = Vec::from_iter(e.map_orientation());
        if scanned {
            lines.push(s::map_ideal_legend());
        }
        orientation.set_label(&lines.join("\n"));
        for area in areas.iter().chain([&legend]) {
            area.queue_draw();
        }
    };
    update();
    glib::timeout_add_local(NUMBERS, move || {
        if shown_in.upgrade().is_none_or(|d| !d.is_mapped()) {
            return glib::ControlFlow::Break;
        }
        update();
        glib::ControlFlow::Continue
    });
    dialog.present(Some(parent));
}
