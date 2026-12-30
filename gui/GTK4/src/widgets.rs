// SPDX-License-Identifier: Apache-2.0
//! Short forms of the widgets the pages are built from.

use crate::{Shared, State};
use gtk::gdk;
use gtk::gio;
use gtk::glib;
use gtk::prelude::*;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use std::cell::Cell;
use std::path::PathBuf;
use std::rc::Rc;
use std::time::{Duration, Instant};
use sweepersim_gui_shared::robot_model::Preset;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{consoles, Session};

/// Do `work` off the thread that draws, then `then` with its value on it.
pub(crate) fn off_thread<T: Send + 'static>(
    work: impl FnOnce() -> T + Send + 'static,
    then: impl FnOnce(T) + 'static,
) {
    let work = gtk::gio::spawn_blocking(work);
    glib::spawn_future_local(async move {
        match work.await {
            Ok(value) => then(value),
            Err(panic) => std::panic::resume_unwind(panic),
        }
    });
}

pub(crate) fn bx(o: gtk::Orientation, spacing: i32) -> gtk::Box {
    gtk::Box::new(o, spacing)
}

/// What a control says when the pointer rests on it, for one that is told again
/// and again. Setting a tooltip starts GTK's wait for whichever is due over
/// again: set at every refresh, none would come up while a run goes on.
pub(crate) fn tip(w: &impl IsA<gtk::Widget>, text: Option<&str>) {
    if w.tooltip_text().as_deref() != text {
        w.set_tooltip_text(text);
    }
}

pub(crate) fn pad(w: &impl IsA<gtk::Widget>, n: i32) {
    w.set_margin_start(n);
    w.set_margin_end(n);
    w.set_margin_top(n);
    w.set_margin_bottom(n);
}

pub(crate) fn label(s: &str, style: &str) -> gtk::Label {
    let l = gtk::Label::new(Some(s));
    l.set_xalign(0.);
    if !style.is_empty() {
        l.add_css_class(style);
    }
    l
}

pub(crate) fn flex() -> gtk::Box {
    let b = bx(H, 0);
    b.set_hexpand(true);
    b
}

pub(crate) fn scroll(w: &impl IsA<gtk::Widget>) -> gtk::ScrolledWindow {
    gtk::ScrolledWindow::builder()
        .child(w)
        .hscrollbar_policy(gtk::PolicyType::Automatic)
        .vexpand(true)
        .build()
}

pub(crate) fn button(name: &str, callback: impl Fn() + 'static) -> gtk::Button {
    let b = gtk::Button::with_label(name);
    b.add_css_class("flat");
    b.connect_clicked(move |_| callback());
    b
}

pub(crate) fn action(s: &Shared, name: &str, f: impl Fn(&mut State) + 'static) -> gtk::Button {
    let s = s.clone();
    button(name, move || f(&mut s.borrow_mut()))
}

pub(crate) fn icon_button(icon: &str, name: &str) -> gtk::Button {
    let b = gtk::Button::from_icon_name(icon);
    b.add_css_class("flat");
    b.set_tooltip_text(Some(name));
    b.update_property(&[gtk::accessible::Property::Label(name)]);
    b
}

/// An action behind a symbol, named for a pointer and a screen reader.
pub(crate) fn icon_action(
    s: &Shared,
    icon: &str,
    name: &str,
    f: impl Fn(&mut State) + 'static,
) -> gtk::Button {
    let s = s.clone();
    let b = icon_button(icon, name);
    b.connect_clicked(move |_| f(&mut s.borrow_mut()));
    b
}

pub(crate) fn toggle(
    s: &Shared,
    name: &str,
    active: bool,
    callback: impl Fn(&mut State, bool) + 'static,
) -> gtk::ToggleButton {
    let b = gtk::ToggleButton::with_label(name);
    b.set_active(active);
    b.add_css_class("flat");
    let s = s.clone();
    b.connect_toggled(move |b| callback(&mut s.borrow_mut(), b.is_active()));
    b
}

pub(crate) fn check_button(
    s: &Shared,
    name: &str,
    active: bool,
    callback: impl Fn(&mut State, bool) + 'static,
) -> gtk::CheckButton {
    let b = gtk::CheckButton::with_label(name);
    b.set_active(active);
    let s = s.clone();
    b.connect_toggled(move |b| callback(&mut s.borrow_mut(), b.is_active()));
    b
}

/// The borrowed form of a list of lines, as GTK takes it.
pub(crate) fn strs(lines: &[String]) -> Vec<&str> {
    lines.iter().map(String::as_str).collect()
}

pub(crate) fn combo(
    s: &Shared,
    items: &[&str],
    idx: u32,
    f: impl Fn(&mut State, u32) + 'static,
) -> gtk::DropDown {
    let b = gtk::DropDown::from_strings(items);
    b.set_selected(idx);
    let s = s.clone();
    // Also set while the window shows the state it holds, which needs nothing back.
    b.connect_selected_notify(move |b| {
        if let Ok(mut s) = s.try_borrow_mut() {
            f(&mut s, b.selected())
        }
    });
    b
}

pub(crate) fn slider() -> gtk::Scale {
    let slider = gtk::Scale::with_range(H, 0., 1., 0.0001);
    slider.set_draw_value(false);
    slider.set_hexpand(true);
    slider.set_value(1.);
    slider
}

pub(crate) fn area(
    s: &Shared,
    name: &str,
    f: impl Fn(&State, &Session, &gtk::cairo::Context, f64, f64) + 'static,
) -> gtk::DrawingArea {
    let a = gtk::DrawingArea::builder()
        .hexpand(true)
        .vexpand(true)
        // A drawing area of no role is generic, and no screen reader is told
        // the name of such a thing.
        .accessible_role(gtk::AccessibleRole::Img)
        .build();
    a.set_tooltip_text(Some(name));
    a.update_property(&[gtk::accessible::Property::Label(name)]);
    let state = s.clone();
    a.set_draw_func(move |_, c, w, h| {
        let v = state.borrow();
        if let Some(e) = &v.run {
            f(&v, e, c, w as f64, h as f64);
        }
    });
    a
}

pub(crate) fn gestures(s: &Shared, w: &impl IsA<gtk::Widget>, stage: bool) {
    let drag = gtk::GestureDrag::new();
    let prev = Rc::new(Cell::new((0., 0.)));
    let start = prev.clone();
    drag.connect_drag_begin(move |g, _, _| {
        start.set((0., 0.));
        if let Some(w) = g.widget() {
            w.grab_focus();
        }
    });
    let st = s.clone();
    drag.connect_drag_update(move |_, x, y| {
        let (a, b) = prev.replace((x, y));
        let mut ui = st.borrow_mut();
        if stage {
            ui.camera.orbit(x - a, y - b);
        } else {
            ui.view.pan.0 += x - a;
            ui.view.pan.1 += y - b;
        }
    });
    w.add_controller(drag);
    let wheel = gtk::EventControllerScroll::new(gtk::EventControllerScrollFlags::VERTICAL);
    let st = s.clone();
    wheel.connect_scroll(move |_, _, dy| {
        let mut ui = st.borrow_mut();
        let f = 1.12f64.powf(-dy);
        if stage {
            ui.camera.scale(f)
        } else {
            ui.view.zoom = sweepersim_gui_shared::choices::zoom(ui.view.zoom * f);
        }
        glib::Propagation::Stop
    });
    w.add_controller(wheel);
    w.set_focusable(true);
    if stage {
        let keys = gtk::EventControllerKey::new();
        let s = s.clone();
        keys.connect_key_pressed(move |_, key, _, _| {
            let cam = &mut s.borrow_mut().camera;
            match key {
                gdk::Key::Left => cam.orbit(-12., 0.),
                gdk::Key::Right => cam.orbit(12., 0.),
                gdk::Key::Up => cam.orbit(0., 12.),
                gdk::Key::Down => cam.orbit(0., -12.),
                gdk::Key::plus | gdk::Key::equal => cam.scale(1.25),
                gdk::Key::minus => cam.scale(0.8),
                gdk::Key::Home => cam.preset(Preset::Fit),
                _ => return glib::Propagation::Proceed,
            }
            glib::Propagation::Stop
        });
        w.add_controller(keys);
    }
}

/// A console's panel: its title, its buttons, its count and its text.
pub(crate) struct Pane {
    pub(crate) title: gtk::Label,
    pub(crate) head: gtk::Box,
    pub(crate) follow: gtk::Button,
    pub(crate) lines: gtk::Label,
    pub(crate) log: Rc<Log>,
}

pub(crate) fn console(title: &str) -> (gtk::Box, Pane) {
    let panel = bx(V, 5);
    panel.set_hexpand(true);
    panel.add_css_class("card");
    let header = label(title, "heading");
    pad(&header, 8);
    let head = bx(H, 0);
    head.append(&header);
    head.append(&flex());
    let count = label("", "caption");
    pad(&count, 8);
    head.append(&count);
    panel.append(&head);
    let view = gtk::TextView::builder()
        .editable(false)
        .monospace(true)
        .wrap_mode(gtk::WrapMode::WordChar)
        .left_margin(10)
        .right_margin(8)
        .bottom_margin(8)
        .top_margin(5)
        .build();
    view.add_css_class("console");
    panel.append(&gtk::Separator::new(H));
    let sw = scroll(&view);
    sw.set_min_content_height(70);
    panel.append(&sw);
    let log = Rc::new(Log::new(view, &sw));
    let followed = log.clone();
    let follow = button(&s::console_follow(), move || followed.follow());
    follow.set_visible(false);
    head.append(&follow);
    let pane = Pane {
        title: header,
        head,
        follow,
        lines: count,
        log,
    };
    (panel, pane)
}

/// A console's text, which follows its end until the reader scrolls away from it,
/// and again once they are back.
pub(crate) struct Log {
    pub(crate) view: gtk::TextView,
    follows: Cell<bool>,
    /// What the reader last did that scrolls the text, and when, until that is judged.
    touched: Rc<Cell<Option<(Touch, Instant)>>>,
}

impl Log {
    /// How long a touch goes on moving the text.
    const GLIDES: Duration = Duration::from_millis(500);

    fn new(view: gtk::TextView, window: &gtk::ScrolledWindow) -> Self {
        let touched = Rc::new(Cell::new(None));
        // Everything on its way to the text or its scroll bar passes here first.
        let events = gtk::EventControllerLegacy::new();
        events.set_propagation_phase(gtk::PropagationPhase::Capture);
        let seen = touched.clone();
        events.connect_event(move |_, event| {
            if let Some(touch) = Touch::of(event) {
                seen.set(Some((touch, Instant::now())));
            }
            glib::Propagation::Proceed
        });
        window.add_controller(events);
        Self {
            view,
            follows: Cell::new(true),
            touched,
        }
    }

    /// Whether the text goes on with what comes.
    pub(crate) fn follows(&self) -> bool {
        self.follows.get()
    }

    /// Back to the end, and on with it.
    pub(crate) fn follow(&self) {
        self.follows.set(true);
        self.touched.set(None);
        self.go_on();
    }

    pub(crate) fn show(&self, text: &str) {
        let at_end = self
            .view
            .vadjustment()
            .is_none_or(|a| a.value() + a.page_size() + 24. >= a.upper());
        // Only the reader takes the text from its end, and not by scrolling down.
        // That it is not there may also mean that GTK has yet to lay out what
        // came last.
        if let Some((touch, when)) = self.touched.get() {
            self.follows
                .set(at_end || touch == Touch::Down && self.follows.get());
            if when.elapsed() > Self::GLIDES {
                self.touched.set(None);
            }
        }
        let update = update_text(&self.view, text);
        if update == Update::Replaced {
            // What the reader had scrolled to is gone, as when a run begins.
            self.follows.set(true);
            self.touched.set(None);
        }
        if update != Update::None || !at_end {
            self.go_on();
        }
    }

    /// To the end, if the text follows it.
    fn go_on(&self) {
        if self.follows.get() {
            let b = self.view.buffer();
            // Text that fits stands at the top: scrolling to its end would move
            // it by the view's margins and cut the first line.
            let (last, high) = self.view.line_yrange(&b.end_iter());
            let margins = self.view.top_margin() + self.view.bottom_margin();
            if let Some(a) = self.view.vadjustment() {
                if f64::from(last + high + margins) <= a.page_size() {
                    a.set_value(0.);
                    return;
                }
            }
            // A mark, as the new lines have no height yet: GTK scrolls to a mark
            // once they do, and to a place in the text at once, too short.
            let end = b
                .mark("end")
                .unwrap_or_else(|| b.create_mark(Some("end"), &b.end_iter(), false));
            self.view.scroll_to_mark(&end, 0., false, 0., 0.);
        }
    }
}

/// What a reader does that scrolls a text.
#[derive(Clone, Copy, PartialEq)]
enum Touch {
    /// Towards the end.
    Down,
    /// Away from it, or either way.
    Other,
}

impl Touch {
    fn of(event: &gdk::Event) -> Option<Self> {
        use gdk::{EventType as T, Key, ScrollDirection as D};
        const DRAGS: gdk::ModifierType = gdk::ModifierType::BUTTON1_MASK;
        let down = match event.event_type() {
            T::Scroll => {
                let wheel = event.downcast_ref::<gdk::ScrollEvent>()?;
                match wheel.direction() {
                    D::Down => true,
                    D::Up => false,
                    // The last event of a glide moves nothing.
                    D::Smooth if wheel.deltas().1 != 0. => wheel.deltas().1 > 0.,
                    _ => return None,
                }
            }
            T::KeyPress => match event.downcast_ref::<gdk::KeyEvent>()?.keyval() {
                Key::Down | Key::Page_Down | Key::End => true,
                Key::Up | Key::Page_Up | Key::Home => false,
                _ => return None,
            },
            T::ButtonPress | T::ButtonRelease => false,
            T::TouchBegin | T::TouchUpdate | T::TouchEnd => false,
            T::MotionNotify if event.modifier_state().contains(DRAGS) => false,
            _ => return None,
        };
        Some(if down { Self::Down } else { Self::Other })
    }
}

/// What new text did to the text shown.
#[derive(PartialEq)]
pub(crate) enum Update {
    None,
    /// Some of its lines stayed.
    WentOn,
    Replaced,
}

/// Shows `text`, and says what that changed. Lines that stay are left as they
/// are: GTK lays out each line it is given, and a whole console ten times a
/// second is more than it gets done beside a moving run.
pub(crate) fn update_text(w: &gtk::TextView, text: &str) -> Update {
    let b = w.buffer();
    let (a, z) = b.bounds();
    let shown = b.text(&a, &z, false);
    if shown == text {
        return Update::None;
    }
    if let Some((gone, new)) = consoles::moved_on(&shown, text) {
        b.set_enable_undo(false);
        if let Some(mut first) = b.iter_at_line(gone as i32) {
            b.delete(&mut b.start_iter(), &mut first);
        }
        b.insert(&mut b.end_iter(), new);
        Update::WentOn
    } else {
        b.set_text(text);
        Update::Replaced
    }
}

pub(crate) fn horizontal(child: &impl IsA<gtk::Widget>) -> gtk::ScrolledWindow {
    gtk::ScrolledWindow::builder()
        .child(child)
        .vscrollbar_policy(gtk::PolicyType::Never)
        .hscrollbar_policy(gtk::PolicyType::Automatic)
        .build()
}

/// Takes what a launcher of the desktop answers: a failure is said in the
/// window, the reader's own dismissal is not one.
pub(crate) fn told(state: &Shared) -> impl FnOnce(Result<(), glib::Error>) + 'static {
    let state = state.clone();
    move |launched| {
        if let Err(why) = launched {
            if !why.matches(gtk::DialogError::Dismissed) {
                state.borrow_mut().host.problem = why.message().to_string();
            }
        }
    }
}

/// Open the file `file` finds with the program the desktop has for it.
pub(crate) fn open_file(state: &Shared, window: Option<gtk::Window>, file: fn() -> PathBuf) {
    let state = state.clone();
    off_thread(
        move || sweepersim_gui_shared::present(file()),
        move |found| match found {
            Ok(file) => gtk::FileLauncher::new(Some(&gio::File::for_path(file))).launch(
                window.as_ref(),
                gio::Cancellable::NONE,
                told(&state),
            ),
            Err(why) => state.borrow_mut().host.problem = why,
        },
    );
}
