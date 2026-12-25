// SPDX-License-Identifier: Apache-2.0
//! The MCU Focus page and the bench's controls.

use crate::draw;
use crate::inspector::inspector_tab;
use crate::widgets::{action, area, button, bx, combo, flex, label, pad, scroll, strs};
use crate::window::page;
use crate::{Shared, State};
use adw::prelude::*;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use sweepersim_gui_shared::channel_name;
use sweepersim_gui_shared::choices;
use sweepersim_gui_shared::scene_view::SceneView;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::CHANNEL_COUNT;

pub(crate) struct Focus {
    pub(crate) page: gtk::Box,
    pub(crate) cpu: gtk::Label,
    pub(crate) registers_rows: Vec<(gtk::Box, gtk::Label, gtk::Label)>,
    pub(crate) bench: gtk::Box,
    /// The bench's forward and turn setpoints.
    pub(crate) setpoints: [gtk::Scale; 2],
    pub(crate) counts: Vec<gtk::Label>,
    pub(crate) diagram: gtk::Box,
    /// The diagram's title and what runs beside the MCU.
    pub(crate) heading: (gtk::Label, gtk::Label),
    pub(crate) recent: gtk::Label,
}

/// The MCU Focus page.
pub(crate) fn focus_page(
    state: &Shared,
    win: &adw::ApplicationWindow,
    pages: &adw::ViewStack,
    areas: &mut Vec<gtk::DrawingArea>,
) -> Focus {
    let focus = page(pages, "focus", &s::screen_mcu_focus());
    let layout = bx(H, 10);
    let left = bx(V, 9);
    left.set_width_request(275);
    let registers = bx(V, 5);
    registers.add_css_class("card");
    registers.add_css_class("inset");
    let cpu = label("Cortex-M3", "heading");
    registers.append(&cpu);
    registers.append(&gtk::Separator::new(H));
    let mut registers_rows = vec![];
    for _ in 0..11 {
        let row = bx(H, 3);
        let key = label("", "caption");
        let val = label("", "caption");
        val.add_css_class("monospace");
        row.append(&key);
        row.append(&flex());
        row.append(&val);
        registers.append(&row);
        registers_rows.push((row, key, val));
    }
    let more = inspector_tab(state, win, 4);
    more.set_label(&format!("{}  ›", s::mcu_all_registers()));
    more.add_css_class("accent");
    more.add_css_class("caption-heading");
    more.set_halign(gtk::Align::Start);
    registers.append(&more);
    left.append(&registers);
    let (bench, setpoints) = bench(state, win);
    left.append(&bench);
    let peripherals = bx(V, 3);
    peripherals.add_css_class("card");
    let cap = label(&s::mcu_peripherals(), "heading");
    pad(&cap, 8);
    peripherals.append(&cap);
    let list = gtk::ListBox::new();
    list.add_css_class("boxed-list");
    let mut counts = vec![];
    for channel in 1..CHANNEL_COUNT {
        let h = bx(H, 5);
        pad(&h, 7);
        h.append(&label(&channel_name(channel), "caption"));
        h.append(&flex());
        let l = label("", "numeric");
        l.add_css_class("caption");
        h.append(&l);
        list.append(&h);
        counts.push(l);
    }
    list.select_row(list.row_at_index(1).as_ref());
    let st = state.clone();
    list.connect_row_selected(move |_, r| {
        if let Some(r) = r {
            st.borrow_mut().bus = r.index() as usize + 1
        }
    });
    let listscroll = scroll(&list);
    listscroll.set_min_content_height(110);
    peripherals.append(&listscroll);
    left.append(&peripherals);
    let sc = scroll(&left);
    sc.set_min_content_width(289);
    sc.set_hexpand(false);
    layout.append(&sc);
    let wire = area(state, &s::mcu_node_signal_paths(), |s, e, c, w, h| {
        draw::wiring(c, e, w, h, s.bus)
    });
    areas.push(wire.clone());
    let diagram = bx(V, 0);
    diagram.add_css_class("card");
    let heading = bx(H, 6);
    pad(&heading, 10);
    let title = label("", "heading");
    heading.append(&title);
    heading.append(&flex());
    let beside = label("", "caption");
    heading.append(&beside);
    diagram.append(&heading);
    diagram.append(&gtk::Separator::new(H));
    diagram.append(&wire);
    layout.append(&diagram);
    let right = bx(V, 7);
    right.set_width_request(330);
    right.set_hexpand(false);
    let detail = bx(V, 6);
    detail.add_css_class("card");
    detail.add_css_class("inset");
    let recent = label("", "monospace");
    recent.add_css_class("caption");
    recent.set_selectable(true);
    recent.set_lines(8);
    detail.append(&label(&s::mcu_latest_title(), "heading"));
    detail.append(&gtk::Separator::new(H));
    detail.append(&recent);
    detail.set_height_request(183);
    right.append(&detail);
    let context = bx(V, 0);
    context.add_css_class("card");
    context.set_overflow(gtk::Overflow::Hidden);
    let open = bx(H, 6);
    open.set_margin_start(10);
    open.append(&label(&s::mcu_physical_context(), "heading"));
    open.append(&flex());
    let scenes = pages.downgrade();
    let back = button(&format!("{}  ›", s::mcu_open_scene()), move || {
        if let Some(sc) = scenes.upgrade() {
            sc.set_visible_child_name("sim")
        }
    });
    back.add_css_class("accent");
    back.add_css_class("caption-heading");
    open.append(&back);
    context.append(&open);
    let mini = area(state, &s::mcu_room_context(), |_, e, c, w, h| {
        draw::scene(c, e, SceneView::default(), w, h, false)
    });
    areas.push(mini.clone());
    mini.set_content_height(135);
    context.append(&mini);
    right.append(&context);
    layout.append(&right);
    focus.append(&layout);
    Focus {
        page: focus,
        cpu,
        registers_rows,
        bench,
        setpoints,
        counts,
        diagram,
        heading: (title, beside),
        recent,
    }
}

fn bench(state: &Shared, win: &adw::ApplicationWindow) -> (gtk::Box, [gtk::Scale; 2]) {
    let b = bx(V, 6);
    b.append(&label(&s::bench_title(), "heading"));
    let r = bx(H, 6);
    r.append(&combo(state, &strs(&choices::step_labels()), 3, |s, i| {
        s.step = choices::STEPS[i as usize]
    }));
    r.append(&action(state, &s::cmd_step(), State::advance));
    b.append(&r);
    for (txt, key) in [
        (s::bench_waiting_reply(), "replies"),
        (s::bench_waiting_imu(), "dataBytes"),
    ] {
        b.append(&action(state, &txt, move |s| {
            if let Some(e) = &mut s.run {
                e.until_next(key == "replies");
            }
        }));
    }
    // The session that opens sets their ranges.
    let forward = gtk::Scale::with_range(H, -300., 300., 10.);
    let turn = gtk::Scale::with_range(H, -1.5, 1.5, 0.05);
    for (name, widget) in [
        (s::bench_forward_unit(), &forward),
        (s::bench_turn_unit(), &turn),
    ] {
        b.append(&label(&name, "caption"));
        widget.set_value(0.);
        widget.set_draw_value(true);
        b.append(widget);
    }
    let drive = bx(H, 4);
    for stop in [false, true] {
        let a = forward.clone();
        let v = turn.clone();
        drive.append(&action(
            state,
            &if stop {
                s::bench_brake()
            } else {
                s::bench_drive()
            },
            move |s| {
                if let Some(e) = &mut s.run {
                    if stop {
                        a.set_value(0.);
                        v.set_value(0.);
                    }
                    e.drive(a.value(), v.value(), stop);
                }
            },
        ));
    }
    b.append(&drive);
    let weak = win.downgrade();
    let st = state.clone();
    b.append(&button(&s::bench_pose(), move || {
        let Some(win) = weak.upgrade() else { return };
        let (r, (w, h)) = {
            let mut s = st.borrow_mut();
            let Some(e) = &mut s.run else { return };
            e.pause_for_pose();
            (e.live, e.scene.extent())
        };
        let dlg = adw::AlertDialog::builder()
            .heading(&s::bench_place_title())
            .body(&s::bench_paused())
            .build();
        let x = gtk::SpinButton::with_range(0., w, 0.05);
        let y = gtk::SpinButton::with_range(0., h, 0.05);
        let angle = gtk::SpinButton::with_range(-360., 360., 1.);
        let form = bx(V, 6);
        for (name, field, value) in [
            (s::bench_x(), &x, r.pose[0]),
            (s::bench_y(), &y, r.pose[1]),
            (s::bench_heading(), &angle, r.pose[2].to_degrees()),
        ] {
            form.append(&label(&name, "caption"));
            field.set_digits(3);
            field.set_value(value);
            form.append(field);
        }
        dlg.set_extra_child(Some(&form));
        dlg.add_response("cancel", &s::btn_cancel());
        dlg.add_response("apply", &s::bench_place());
        let state = st.clone();
        dlg.connect_response(Some("apply"), move |_, _| {
            if let Some(e) = &mut state.borrow_mut().run {
                e.place(x.value(), y.value(), angle.value().to_radians());
            }
        });
        dlg.present(Some(&win));
    }));
    (b, [forward, turn])
}
