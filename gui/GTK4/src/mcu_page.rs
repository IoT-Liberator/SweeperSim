// SPDX-License-Identifier: Apache-2.0
//! The MCU Focus page and the bench's controls.

use crate::draw;
use crate::inspector::inspector_button;
use crate::widgets::{action, area, button, bx, combo, flex, label, pad, scroll, strs};
use crate::window::page;
use crate::{Shared, State};
use adw::prelude::*;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use sweepersim_gui_shared::channels::{data, Row};
use sweepersim_gui_shared::choices;
use sweepersim_gui_shared::scene_view::SceneView;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::Session;

/// The most rows a peripheral's detail has.
const DETAIL_LINES: usize = 10;

/// One line of a card: a name and, at the right, its value.
pub(crate) struct Line {
    row: gtk::Box,
    key: gtk::Label,
    value: gtk::Label,
}

impl Line {
    fn new(card: &gtk::Box) -> Self {
        let row = bx(H, 3);
        let key = label("", "caption");
        let value = label("", "caption");
        value.add_css_class("monospace");
        value.set_selectable(true);
        // Marked with the pointer; opening the page puts no caret in it.
        value.set_focusable(false);
        value.set_ellipsize(gtk::pango::EllipsizeMode::Middle);
        row.append(&key);
        row.append(&flex());
        row.append(&value);
        card.append(&row);
        Line { row, key, value }
    }
}

/// Show `rows` in `lines`, and no line beyond them.
fn fill(lines: &[Line], rows: &[(String, String)]) {
    for (i, line) in lines.iter().enumerate() {
        line.row.set_visible(i < rows.len());
        if let Some((key, value)) = rows.get(i) {
            line.key.set_label(key);
            line.value.set_label(value);
        }
    }
}

fn card(title: &str) -> (gtk::Box, gtk::Label) {
    let card = bx(V, 5);
    card.add_css_class("card");
    card.add_css_class("inset");
    let heading = label(title, "heading");
    card.append(&heading);
    card.append(&gtk::Separator::new(H));
    (card, heading)
}

pub(crate) struct Focus {
    pub(crate) page: gtk::Box,
    cpu: gtk::Label,
    cpu_lines: Vec<Line>,
    registers: Vec<Line>,
    no_registers: gtk::Label,
    pub(crate) bench: gtk::Box,
    /// The bench's forward and turn setpoints.
    pub(crate) setpoints: [gtk::Scale; 2],
    /// The rows of the list of peripherals: its name and its count.
    list: Vec<(gtk::Label, gtk::Label)>,
    pub(crate) diagram: gtk::Box,
    /// The diagram's title and what runs beside the MCU.
    heading: (gtk::Label, gtk::Label),
    detail: gtk::Label,
    detail_lines: Vec<Line>,
    pub(crate) recent: gtk::Label,
}

impl Focus {
    /// The page's texts, for the chosen row of the list of peripherals.
    pub(crate) fn show(&self, e: &Session, chosen: usize) {
        let chosen = Row::at(chosen);
        self.cpu.set_label(&e.processor_title());
        fill(&self.cpu_lines, &e.processor());
        let registers = e.cpu_registers();
        self.no_registers.set_visible(registers.is_none());
        fill(&self.registers, &registers.unwrap_or_default());
        let (title, beside) = e.diagram_heading();
        self.heading.0.set_label(&title);
        self.heading.1.set_label(&beside);
        let rows = self.list.iter().zip(e.row_names());
        for (((name, count), named), value) in rows.zip(e.peripheral_counts()) {
            // A row the robot has no such thing for takes no room.
            if let Some(row) = name.parent().and_then(|line| line.parent()) {
                row.set_visible(named.is_some());
            }
            name.set_label(named.as_deref().unwrap_or_default());
            count.set_label(&value);
        }
        self.detail
            .set_label(&chosen.name(&e.board).unwrap_or_default());
        fill(&self.detail_lines, &e.peripheral_detail(chosen));
        self.recent.set_label(&e.latest_transfers(chosen));
    }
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
    let (processor, cpu) = card("");
    let cpu_lines = data().cpu.iter().map(|_| Line::new(&processor)).collect();
    processor.append(&label(&s::mcu_registers(), "heading"));
    let no_registers = label(&s::mcu_no_registers(), "caption");
    no_registers.set_wrap(true);
    no_registers.set_max_width_chars(34);
    processor.append(&no_registers);
    let registers = data()
        .registers
        .iter()
        .map(|_| Line::new(&processor))
        .collect();
    let more = inspector_button(state, win, "processors");
    more.set_label(&format!("{}  ›", s::mcu_all_registers()));
    more.add_css_class("accent");
    more.add_css_class("caption-heading");
    more.set_halign(gtk::Align::Start);
    processor.append(&more);
    left.append(&processor);
    let (bench, setpoints) = bench(state, win);
    left.append(&bench);
    let (peripherals, list) = peripherals(state);
    let sc = scroll(&left);
    sc.set_min_content_width(289);
    // The list, which the rest of the page follows, stays in sight.
    let side = bx(V, 9);
    side.set_hexpand(false);
    side.append(&sc);
    side.append(&peripherals);
    layout.append(&side);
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
    let (inspector, detail) = card("");
    let detail_lines = (0..DETAIL_LINES).map(|_| Line::new(&inspector)).collect();
    right.append(&inspector);
    let (latest, _) = card(&s::mcu_latest_title());
    let recent = label("", "monospace");
    recent.add_css_class("caption");
    recent.set_selectable(true);
    latest.append(&recent);
    right.append(&latest);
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
    // The whole scene, with the trail and the scanner's echoes.
    let mini = area(state, &s::mcu_room_context(), |_, e, c, w, h| {
        draw::scene(c, e, SceneView::default(), w, h, false)
    });
    areas.push(mini.clone());
    mini.set_content_height(200);
    context.append(&mini);
    right.append(&context);
    let column = scroll(&right);
    column.set_min_content_width(344);
    column.set_hexpand(false);
    layout.append(&column);
    focus.append(&layout);
    Focus {
        page: focus,
        cpu,
        cpu_lines,
        registers,
        no_registers,
        bench,
        setpoints,
        list,
        diagram,
        heading: (title, beside),
        detail,
        detail_lines,
        recent,
    }
}

/// The list of peripherals and their channels, each channel with its count.
fn peripherals(state: &Shared) -> (gtk::Box, Vec<(gtk::Label, gtk::Label)>) {
    let peripherals = bx(V, 3);
    peripherals.add_css_class("card");
    let cap = label(&s::mcu_peripherals(), "heading");
    pad(&cap, 8);
    peripherals.append(&cap);
    let list = gtk::ListBox::new();
    list.add_css_class("boxed-list");
    let mut lines = vec![];
    for row in Row::all() {
        let h = bx(H, 5);
        pad(&h, 5);
        // Named once a run says which robot it is.
        let name = label("", "caption");
        match row {
            Row::Peripheral(_) => name.add_css_class("heading"),
            Row::Channel(_) => name.set_margin_start(12),
        }
        h.append(&name);
        h.append(&flex());
        let l = label("", "numeric");
        l.add_css_class("caption");
        h.append(&l);
        list.append(&h);
        lines.push((name, l));
    }
    let chosen = state.borrow().bus;
    list.select_row(list.row_at_index(chosen as i32).as_ref());
    let st = state.clone();
    list.connect_row_selected(move |_, r| {
        if let Some(r) = r {
            st.borrow_mut().bus = r.index() as usize
        }
    });
    let rows = scroll(&list);
    rows.set_min_content_height(190);
    peripherals.append(&rows);
    (peripherals, lines)
}

fn bench(state: &Shared, win: &adw::ApplicationWindow) -> (gtk::Box, [gtk::Scale; 2]) {
    let b = bx(V, 6);
    b.append(&label(&s::bench_title(), "heading"));
    let r = bx(H, 6);
    r.append(&combo(
        state,
        &strs(&choices::step_labels()),
        choices::STEP_AT_START as u32,
        |s, i| s.step = choices::STEPS[i as usize],
    ));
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
