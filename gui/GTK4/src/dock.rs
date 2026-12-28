// SPDX-License-Identifier: Apache-2.0
//! The bottom dock: the two consoles and the logic analyzer.

use crate::draw;
use crate::widgets::{
    area, button, bx, check_button, combo, console, flex, horizontal, label, pad, scroll, slider,
    strs, Log,
};
use crate::Shared;
use adw::prelude::*;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use sweepersim_gui_shared::choices;
use sweepersim_gui_shared::strings as s;

pub(crate) struct Consoles {
    pub(crate) lp: gtk::Box,
    pub(crate) linux: Log,
    pub(crate) linux_lines: gtk::Label,
    pub(crate) mp: gtk::Box,
    /// The MCU's port, which only its console has.
    pub(crate) port: gtk::Label,
    pub(crate) stm: Log,
    pub(crate) stm_lines: gtk::Label,
    pub(crate) uart: gtk::Entry,
    /// The field to type into and its button.
    pub(crate) typing: gtk::Box,
}

/// The two serial consoles.
pub(crate) fn consoles(state: &Shared) -> Consoles {
    let (lp, linux, linux_lines) = console(&s::panel_linux_console());
    let (mp, stm, stm_lines) = console(&s::panel_mcu_console());
    let readonly = label(&s::panel_readonly("USART1"), "caption");
    readonly.add_css_class("secondary");
    pad(&readonly, 12);
    mp.append(&readonly);
    let port = readonly;
    let uart = gtk::Entry::builder()
        .placeholder_text(&s::console_command())
        .hexpand(true)
        .max_length(1000)
        .build();
    let st = state.clone();
    uart.connect_activate(move |u| {
        if let Some(e) = &mut st.borrow_mut().run {
            e.uart(&u.text());
            u.set_text("");
        }
    });
    let tx = bx(H, 3);
    pad(&tx, 4);
    tx.append(&uart);
    let ent = uart.clone();
    tx.append(&button(&s::console_send(), move || ent.emit_activate()));
    lp.append(&tx);
    Consoles {
        lp,
        linux,
        linux_lines,
        mp,
        port,
        stm,
        stm_lines,
        uart,
        typing: tx,
    }
}

pub(crate) struct Analyzer {
    pub(crate) logic: gtk::Box,
    pub(crate) trace: gtk::Stack,
    pub(crate) bytes: gtk::TextView,
    pub(crate) review: gtk::Scale,
    pub(crate) cursor: gtk::Label,
    /// The choice of the MCU's lanes.
    pub(crate) mcu: gtk::CheckButton,
}

/// The logic analyzer and the bytes it recorded.
pub(crate) fn analyzer(state: &Shared, areas: &mut Vec<gtk::DrawingArea>) -> Analyzer {
    let logic = bx(V, 3);
    logic.add_css_class("card");
    let logic_header = bx(H, 4);
    let trace = gtk::Stack::builder().vexpand(true).build();
    let analyzer = gtk::StackSwitcher::builder().stack(&trace).build();
    analyzer.add_css_class("caption-heading");
    logic_header.append(&analyzer);
    logic_header.append(&flex());
    let mcu = check_button(state, "MCU", true, |s, b| s.mcu = b);
    logic_header.append(&mcu);
    logic_header.append(&check_button(state, &s::term_linux_cpu(), true, |s, b| {
        s.linux = b
    }));
    logic_header.append(&combo(state, &strs(&choices::span_labels()), 2, |s, i| {
        s.span = choices::span(i as usize)
    }));
    logic.append(&horizontal(&logic_header));

    let lines = area(state, &s::analyzer_title(), |s, e, c, w, h| {
        draw::logic(c, e, w, h, s.review, s.span, s.mcu, s.linux)
    });
    areas.push(lines.clone());
    lines.set_content_height(205);
    trace.add_titled(&scroll(&lines), Some("logic"), &s::analyzer_title());
    let bytes = gtk::TextView::builder()
        .editable(false)
        .monospace(true)
        .build();
    trace.add_titled(&scroll(&bytes), Some("bytes"), &s::analyzer_bytes());
    logic.append(&trace);
    let trail = bx(H, 2);

    let review = slider();
    let st = state.clone();
    review.connect_value_changed(move |v| {
        let mut s = st.borrow_mut();
        s.review = s
            .run
            .as_ref()
            .map_or(u64::MAX, |e| e.review_tick(v.value()));
    });
    trail.append(&review);
    let cursor = label("", "caption");
    cursor.add_css_class("numeric");
    trail.append(&cursor);
    let rv = review.clone();
    trail.append(&button(&s::analyzer_latest(), move || rv.set_value(1.)));
    logic.append(&trail);
    Analyzer {
        logic,
        trace,
        bytes,
        review,
        cursor,
        mcu,
    }
}

pub(crate) struct Dock {
    pub(crate) dock: gtk::Box,
    pub(crate) wide: gtk::Paned,
    pub(crate) narrow: gtk::Stack,
    pub(crate) tabs: gtk::StackSwitcher,
    pub(crate) bins: [adw::Bin; 3],
    pub(crate) slots: [adw::Bin; 3],
}

/// The bottom dock: three panes side by side, or tabs when narrow.
pub(crate) fn dock() -> Dock {
    let wide = gtk::Paned::builder()
        .orientation(H)
        .wide_handle(true)
        .position(800)
        .vexpand(true)
        .build();
    let inner = gtk::Paned::builder()
        .orientation(H)
        .wide_handle(true)
        .position(390)
        .build();
    let bins = [adw::Bin::new(), adw::Bin::new(), adw::Bin::new()];
    inner.set_start_child(Some(&bins[0]));
    inner.set_end_child(Some(&bins[1]));
    wide.set_start_child(Some(&inner));
    wide.set_end_child(Some(&bins[2]));
    let dock = bx(V, 4);
    pad(&dock, 7);
    dock.append(&wide);
    let narrow = gtk::Stack::builder().vexpand(true).build();
    let slots = [adw::Bin::new(), adw::Bin::new(), adw::Bin::new()];
    for (i, (id, title)) in [
        ("linux", s::term_linux_cpu()),
        ("mcu", s::term_mcu()),
        ("analyzer", s::panel_analyzer()),
    ]
    .into_iter()
    .enumerate()
    {
        narrow.add_titled(&slots[i], Some(id), &title);
    }
    let tabs = gtk::StackSwitcher::builder()
        .stack(&narrow)
        .halign(gtk::Align::Center)
        .build();
    dock.append(&tabs);
    dock.append(&narrow);
    Dock {
        dock,
        wide,
        narrow,
        tabs,
        bins,
        slots,
    }
}
