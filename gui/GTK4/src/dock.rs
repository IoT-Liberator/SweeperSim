// SPDX-License-Identifier: Apache-2.0
//! The bottom dock: the two consoles and the logic analyzer.

use crate::draw;
use crate::widgets::{
    area, button, bx, check_button, combo, console, flex, horizontal, icon_button, label, pad,
    scroll, slider, strs, told, Pane,
};
use crate::Shared;
use adw::prelude::*;
use gtk::glib;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use std::cell::RefCell;
use std::rc::Rc;
use sweepersim_gui_shared::channels::data;
use sweepersim_gui_shared::choices;
use sweepersim_gui_shared::drawing;
use sweepersim_gui_shared::shortcuts::Command;
use sweepersim_gui_shared::strings as s;

pub(crate) struct Consoles {
    pub(crate) linux_panel: gtk::Box,
    pub(crate) linux: Pane,
    pub(crate) mcu_panel: gtk::Box,
    /// The MCU's port, which only its console has.
    pub(crate) port: gtk::Label,
    pub(crate) mcu: Pane,
    /// The field to type into and its button.
    pub(crate) typing: gtk::Box,
    /// Shows the run's events file in the file manager.
    pub(crate) log_file: gtk::Button,
}

/// The two serial consoles.
pub(crate) fn consoles(state: &Shared) -> Consoles {
    let (linux_panel, linux) = console(&s::panel_linux_console());
    let (mcu_panel, mcu) = console(&s::panel_mcu_console());
    let readonly = label("", "caption");
    readonly.add_css_class("secondary");
    pad(&readonly, 12);
    mcu_panel.append(&readonly);
    let port = readonly;
    let log_file = icon_button("text-x-generic-symbolic", &s::console_show_log());
    let st = state.clone();
    log_file.connect_clicked(move |button| {
        let path = st.borrow().run.as_ref().and_then(|e| e.log_file());
        let Some(path) = path else { return };
        let window = button.root().and_downcast::<gtk::Window>();
        gtk::FileLauncher::new(Some(&gtk::gio::File::for_path(path))).open_containing_folder(
            window.as_ref(),
            gtk::gio::Cancellable::NONE,
            told(&st),
        );
    });
    linux.head.append(&log_file);
    let uart = gtk::Entry::builder()
        .placeholder_text(&s::console_command())
        .hexpand(true)
        .max_length(1000)
        .build();
    let st = state.clone();
    uart.connect_activate(move |u| {
        if let Some(e) = &mut st.borrow_mut().run {
            if e.takes_input() {
                e.uart(&u.text());
                u.set_text("");
            }
        }
    });
    let tx = bx(H, 3);
    pad(&tx, 4);
    tx.append(&uart);
    let ent = uart.clone();
    tx.append(&button(&s::console_send(), move || ent.emit_activate()));
    linux_panel.append(&tx);
    Consoles {
        linux_panel,
        linux,
        mcu_panel,
        port,
        mcu,
        typing: tx,
        log_file,
    }
}

pub(crate) struct Analyzer {
    pub(crate) logic: gtk::Box,
    /// Opens the analyzer in a window of its own.
    pub(crate) expand: gtk::Button,
    pub(crate) trace: gtk::Stack,
    pub(crate) bytes: gtk::TextView,
    /// The bytes' column titles, and how many of the transfers are listed.
    pub(crate) columns: gtk::Label,
    pub(crate) shown: gtk::Label,
    pub(crate) review: gtk::Scale,
    pub(crate) cursor: gtk::Label,
    /// The choice of the MCU's lanes.
    pub(crate) mcu: gtk::CheckButton,
    /// The choice of one channel, after that of all.
    pub(crate) channel: gtk::DropDown,
}

impl Analyzer {
    /// Put the board's names into the choice of one channel.
    pub(crate) fn name_channels(&self, names: Vec<String>) {
        let list = self.channel.model().and_downcast::<gtk::StringList>();
        let Some(list) = list else { return };
        let told: Vec<_> = (1..list.n_items()).filter_map(|i| list.string(i)).collect();
        if !told.iter().map(|name| name.as_str()).eq(&names) {
            let chosen = self.channel.selected();
            let names: Vec<_> = names.iter().map(String::as_str).collect();
            list.splice(1, list.n_items() - 1, &names);
            self.channel.set_selected(chosen);
        }
    }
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
    // The channels are named once a run says which board they are of.
    let names = vec![s::analyzer_all_channels()];
    let channel = combo(state, &strs(&names), 0, |s, i| {
        s.lane = (i as usize).checked_sub(1)
    });
    channel.set_tooltip_text(Some(&s::analyzer_one_channel()));
    channel.update_property(&[gtk::accessible::Property::Label(&s::analyzer_one_channel())]);
    logic_header.append(&channel);
    let mcu = check_button(state, &s::term_mcu(), true, |s, b| s.mcu = b);
    logic_header.append(&mcu);
    logic_header.append(&check_button(state, &s::term_linux_cpu(), true, |s, b| {
        s.linux = b
    }));
    logic_header.append(&combo(
        state,
        &strs(&choices::span_labels()),
        choices::SPAN_AT_START as u32,
        |s, i| s.analyzer_span = choices::span(i as usize),
    ));
    let expand = icon_button("view-fullscreen-symbolic", &s::analyzer_separate());
    let window_key = Command::AnalyzerWindow.label();
    expand.set_tooltip_text(Some(&s::cmd_tip(&s::analyzer_separate(), &window_key)));
    let own: Rc<RefCell<Option<adw::Window>>> = Rc::default();
    let panel = logic.downgrade();
    expand.connect_clicked(move |button| {
        if let Some(panel) = panel.upgrade() {
            detach(&own, &panel, button);
        }
    });
    // Beside what scrolls, so that it is in sight in a narrow panel too.
    let bar = bx(H, 4);
    let choices = horizontal(&logic_header);
    choices.set_hexpand(true);
    bar.append(&choices);
    bar.append(&expand);
    logic.append(&bar);

    let lines = area(state, &s::analyzer_title(), |s, e, c, w, h| {
        draw::logic(
            c,
            e,
            w,
            h,
            s.analyzer_cursor,
            s.analyzer_span,
            s.mcu,
            s.linux,
            s.lane,
        )
    });
    areas.push(lines.clone());
    lines.set_content_height(drawing::logic_height(data().channels.len()) as i32);
    let click = gtk::GestureClick::new();
    let (st, choose) = (state.clone(), channel.clone());
    click.connect_pressed(move |gesture, _, _, y| {
        let Some(area) = gesture.widget() else { return };
        let lane = {
            let s = st.borrow();
            s.run.as_ref().and_then(|e| {
                let lanes = e.lanes(s.analyzer_cursor, s.analyzer_span, s.mcu, s.linux);
                drawing::lane_at(&lanes, area.height().into(), y)
            })
        };
        if let Some(lane) = lane {
            choose.set_selected(lane as u32 + 1);
        }
    });
    lines.add_controller(click);
    trace.add_titled(&scroll(&lines), Some("logic"), &s::analyzer_title());

    let table = bx(V, 2);
    let head = bx(H, 4);
    pad(&head, 4);
    let columns = label("", "monospace");
    columns.add_css_class("caption");
    let shown = label("", "numeric");
    shown.add_css_class("caption");
    head.append(&columns);
    head.append(&flex());
    head.append(&shown);
    table.append(&head);
    let bytes = gtk::TextView::builder()
        .editable(false)
        .monospace(true)
        .left_margin(4)
        .build();
    bytes.add_css_class("caption");
    let rows = scroll(&bytes);
    rows.set_vexpand(true);
    table.append(&rows);
    trace.add_titled(&table, Some("bytes"), &s::analyzer_bytes());
    logic.append(&trace);

    let trail = bx(H, 2);
    let review = slider();
    let st = state.clone();
    review.connect_value_changed(move |v| {
        let mut s = st.borrow_mut();
        s.analyzer_cursor = s
            .run
            .as_ref()
            .map_or(u64::MAX, |e| e.review_tick(v.value()));
    });
    for (later, icon, name) in [
        (false, "go-previous-symbolic", s::analyzer_previous()),
        (true, "go-next-symbolic", s::analyzer_next()),
    ] {
        let b = icon_button(icon, &name);
        let (st, slider) = (state.clone(), review.clone());
        b.connect_clicked(move |_| {
            let next = {
                let s = st.borrow();
                s.run.as_ref().map(|e| {
                    let tick = e.step_review(s.analyzer_cursor, s.analyzer_span, later);
                    (tick, e.review_position(tick))
                })
            };
            if let Some((tick, position)) = next {
                slider.set_value(position);
                // The slider is coarser than a tick.
                st.borrow_mut().analyzer_cursor = tick;
            }
        });
        trail.append(&b);
    }
    trail.append(&review);
    let cursor = label("", "caption");
    cursor.add_css_class("numeric");
    trail.append(&cursor);
    let rv = review.clone();
    trail.append(&button(&s::analyzer_latest(), move || rv.set_value(1.)));
    logic.append(&trail);
    Analyzer {
        logic,
        expand,
        trace,
        bytes,
        columns,
        shown,
        review,
        cursor,
        mcu,
        channel,
    }
}

/// Give the analyzer a window of its own. Closing it leaves the panel without
/// a place, and the dock then puts it back into its own.
fn detach(own: &Rc<RefCell<Option<adw::Window>>>, panel: &gtk::Box, button: &gtk::Button) {
    if let Some(window) = own.borrow().as_ref() {
        window.present();
        return;
    }
    let Some(bin) = panel.parent().and_downcast::<adw::Bin>() else {
        return;
    };
    let main = button.root().and_downcast::<gtk::Window>();
    bin.set_child(gtk::Widget::NONE);
    let view = adw::ToolbarView::new();
    view.add_top_bar(&adw::HeaderBar::new());
    view.set_content(Some(panel));
    let window = adw::Window::builder()
        .title(s::status_window(&s::analyzer_window_title()))
        .default_width(820)
        .default_height(540)
        .content(&view)
        .build();
    if let Some(main) = &main {
        // It goes when the main window does.
        window.set_transient_for(Some(main));
        window.set_destroy_with_parent(true);
    }
    let held = own.clone();
    window.connect_close_request(move |_| {
        view.set_content(gtk::Widget::NONE);
        held.borrow_mut().take();
        glib::Propagation::Proceed
    });
    window.present();
    own.borrow_mut().replace(window);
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
