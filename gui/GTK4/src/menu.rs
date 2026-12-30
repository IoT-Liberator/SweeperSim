// SPDX-License-Identifier: Apache-2.0
//! The main menu, the window's actions and their shortcuts.

use crate::controls::{choose, settings};
use crate::dock::Analyzer;
use crate::inspector::inspector_action;
use crate::scenes::Scenes;
use crate::widgets::off_thread;
use crate::{Shared, State};
use adw::prelude::*;
use gtk::{gio, glib};
use std::cell::Cell;
use sweepersim_gui_shared::choices;
use sweepersim_gui_shared::file_dialog::FileDialog;
use sweepersim_gui_shared::parts::PanelKey;
use sweepersim_gui_shared::parts::{self, Item, Removable};
use sweepersim_gui_shared::robot_model;
use sweepersim_gui_shared::shortcuts::{self, Command};
use sweepersim_gui_shared::strings as s;

pub fn menu(
    app: &adw::Application,
    win: &adw::ApplicationWindow,
    st: &Shared,
    pages: &adw::ViewStack,
    side: &adw::OverlaySplitView,
    scenes: &Scenes,
    analyzer: &Analyzer,
) -> (gtk::MenuButton, PartsMenu) {
    let parts = PartsMenu::new(win, st);
    let main = gtk::MenuButton::builder()
        .icon_name("open-menu-symbolic")
        .tooltip_text(&s::menu_main_tip(&Command::MainMenu.label()))
        .menu_model(&items(&parts.section, &scenes.list))
        .build();
    let actions = Actions { app, win };
    session_actions(&actions, st, pages, side);
    zoom_actions(&actions, st, pages);
    analyzer_action(&actions, analyzer);
    export_actions(&actions, st);
    app_actions(&actions, &main);
    (main, parts)
}

/// The menu's items by what they are about: the session, the robot, recordings,
/// the look, and the application.
fn items(robot: &gio::Menu, scenes: &gio::Menu) -> gio::Menu {
    let menu = gio::Menu::new();
    let session = section(&[("open", s::menu_open_scene())]);
    session.append_submenu(Some(&s::menu_scene()), scenes);
    for (action, title) in [
        ("settings", s::menu_session_settings()),
        ("stop", s::menu_stop_session()),
    ] {
        session.append(Some(&title), Some(&format!("win.{action}")));
    }
    menu.append_section(None, &session);
    menu.append_section(None, robot);
    menu.append_section(
        None,
        &section(&[
            ("rays", s::menu_export_lidar()),
            ("transfers", s::menu_export_transfers()),
            ("viewer", s::menu_viewer()),
        ]),
    );
    let look = gio::Menu::new();
    look.append_submenu(
        Some(&s::menu_appearance()),
        &section(&[
            ("appearance::system", s::menu_system()),
            ("appearance::light", s::menu_light()),
            ("appearance::dark", s::menu_dark()),
        ]),
    );
    menu.append_section(None, &look);
    menu.append_section(
        None,
        &section(&[
            ("guide", s::menu_guide()),
            ("shortcuts", s::menu_shortcuts()),
            ("about", s::about_item(&s::app_name())),
            ("quit", s::menu_quit()),
        ]),
    );
    menu
}

fn section(items: &[(&str, String)]) -> gio::Menu {
    let section = gio::Menu::new();
    for (action, title) in items {
        section.append(Some(title), Some(&format!("win.{action}")));
    }
    section
}

/// The menu's section about the robot, which ends with a checkable item for each
/// removable part of the run's robot.
pub struct PartsMenu {
    section: gio::Menu,
    actions: [gio::SimpleAction; 3],
    /// The parts the section lists.
    listed: Cell<[bool; 3]>,
}

impl PartsMenu {
    /// The items before the parts.
    const FIXED: [(&'static str, fn() -> String); 2] = [
        ("sidebar", s::menu_show_robot),
        ("inspect", s::menu_inspector_window),
    ];

    fn new(win: &adw::ApplicationWindow, st: &Shared) -> Self {
        let actions = Removable::ALL.map(|part| {
            let action =
                gio::SimpleAction::new_stateful(&part_action(part), None, &false.to_variant());
            let st = st.clone();
            action.connect_activate(move |action, _| {
                let fitted = action.state().and_then(|s| s.get()).unwrap_or(false);
                if let Some(run) = &mut st.borrow_mut().run {
                    run.fit(part, !fitted);
                }
            });
            win.add_action(&action);
            action
        });
        Self {
            section: section(&Self::FIXED.map(|(action, title)| (action, title()))),
            actions,
            listed: Default::default(),
        }
    }

    pub fn show(&self, items: [Option<Item>; 3]) {
        let listed = items.map(|item| item.is_some());
        if self.listed.replace(listed) != listed {
            let fixed = Self::FIXED.len() as i32;
            while self.section.n_items() > fixed {
                self.section.remove(fixed);
            }
            for item in items.iter().flatten() {
                let id = format!("win.{}", part_action(item.part));
                self.section
                    .append(Some(&parts::label(item.part)), Some(&id));
            }
        }
        for (action, item) in self.actions.iter().zip(items) {
            action.set_enabled(item.is_some_and(|i| i.enabled));
            action.set_state(&item.is_some_and(|i| i.fitted).to_variant());
        }
    }
}

fn part_action(part: Removable) -> String {
    format!("part-{}", part.id())
}

/// The window's actions and their shortcuts.
struct Actions<'a> {
    app: &'a adw::Application,
    win: &'a adw::ApplicationWindow,
}

impl Actions<'_> {
    fn add(&self, name: &str, command: Option<Command>, f: Box<dyn Fn()>) {
        let Actions { app, win } = self;
        let action = gio::SimpleAction::new(name, None);
        action.connect_activate(move |_, _| f());
        win.add_action(&action);
        if let Some(command) = command {
            set_keys(app, &format!("win.{name}"), command);
        }
    }
}

fn set_keys(app: &adw::Application, action: &str, command: Command) {
    let keys = command.accelerators();
    let keys: Vec<&str> = keys.iter().map(String::as_str).collect();
    app.set_accels_for_action(action, &keys);
}

/// Zoom of the screen in front, of those that have one.
fn zoom_actions(actions: &Actions, st: &Shared, pages: &adw::ViewStack) {
    type Zoom = fn(&mut State);
    let zooms: [(&str, Command, Zoom, Zoom); 3] = [
        (
            "zoom-in",
            Command::ZoomIn,
            |s| s.view.zoom = choices::zoom(s.view.zoom * 1.25),
            |s| s.camera.scale(1.25),
        ),
        (
            "zoom-out",
            Command::ZoomOut,
            |s| s.view.zoom = choices::zoom(s.view.zoom * 0.8),
            |s| s.camera.scale(0.8),
        ),
        (
            "zoom-fit",
            Command::ZoomFit,
            |s| s.view.reset(),
            |s| s.camera.preset(0),
        ),
    ];
    for (name, command, scene, model) in zooms {
        let (st, pages) = (st.clone(), pages.clone());
        actions.add(
            name,
            Some(command),
            Box::new(move || match pages.visible_child_name().as_deref() {
                Some("sim") => scene(&mut st.borrow_mut()),
                Some("model") => model(&mut st.borrow_mut()),
                _ => {}
            }),
        );
    }
}

/// The analyzer's own window, for a robot that has an analyzer.
fn analyzer_action(actions: &Actions, analyzer: &Analyzer) {
    let (panel, expand) = (analyzer.logic.clone(), analyzer.expand.clone());
    actions.add(
        "analyzer",
        Some(Command::AnalyzerWindow),
        Box::new(move || {
            if panel.get_visible() {
                expand.emit_clicked()
            }
        }),
    );
}

/// Views, physical keys, the session and its run.
fn session_actions(
    actions: &Actions,
    st: &Shared,
    pages: &adw::ViewStack,
    side: &adw::OverlaySplitView,
) {
    let win = actions.win;
    for (name, command) in [
        ("sim", Command::Simulation),
        ("focus", Command::McuFocus),
        ("model", Command::Model),
        ("physics", Command::Physics),
    ] {
        let p = pages.clone();
        let show = Box::new(move || p.set_visible_child_name(name));
        actions.add(name, Some(command), show);
    }
    for key in PanelKey::ALL {
        let s = st.clone();
        actions.add(
            &format!("key-{}", key.letter()),
            Some(key.command()),
            Box::new(move || s.borrow_mut().key(key)),
        );
    }
    let s = st.clone();
    let w = win.downgrade();
    actions.add(
        "open",
        Some(Command::OpenScene),
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                let state = s.clone();
                choose(&w, &s::open_panel_title(), FileDialog::Scene, move |path| {
                    let mut s = state.borrow_mut();
                    let mut cfg = s.host.settings.clone();
                    cfg.scene = path;
                    s.restart(cfg);
                });
            }
        }),
    );
    let s = st.clone();
    let w = win.downgrade();
    actions.add(
        "settings",
        Some(Command::SessionSettings),
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                settings(&s, &w, None)
            }
        }),
    );
    // Checked while the column is there.
    win.add_action(&gio::PropertyAction::new("sidebar", side, "show-sidebar"));
    set_keys(actions.app, "win.sidebar", Command::RobotColumn);
    let inspector = inspector_action(st, win);
    actions.add(
        "inspect",
        Some(Command::Inspector),
        Box::new(move || inspector.emit_clicked()),
    );
    let s = st.clone();
    let w = win.downgrade();
    actions.add(
        "play",
        None,
        Box::new(move || {
            if !w.upgrade().is_some_and(|w| in_dialog(&w)) {
                s.borrow_mut().play()
            }
        }),
    );
    run_on_space(win);
    let s = st.clone();
    let w = win.downgrade();
    actions.add(
        "step",
        None,
        Box::new(move || {
            if !w.upgrade().is_some_and(|w| in_dialog(&w)) {
                s.borrow_mut().advance()
            }
        }),
    );
    step_unless_typing(win);
    let s = st.clone();
    actions.add(
        "restart",
        Some(Command::Reset),
        Box::new(move || {
            let mut s = s.borrow_mut();
            let opt = s.host.settings.clone();
            s.restart(opt)
        }),
    );
    let s = st.clone();
    actions.add(
        "stop",
        Some(Command::Stop),
        Box::new(move || s.borrow_mut().stop()),
    );
}

/// An application accelerator would take Space before the focused widget does.
/// This one acts only on a key that nothing else wanted: a text field types it
/// and a focused button or switch is pressed.
fn run_on_space(win: &adw::ApplicationWindow) {
    let keys = gtk::ShortcutController::new();
    for key in Command::RunPause.accelerators() {
        keys.add_shortcut(gtk::Shortcut::new(
            gtk::ShortcutTrigger::parse_string(&key),
            Some(gtk::NamedAction::new("win.play")),
        ));
    }
    win.add_controller(keys);
}

/// A dialog is in front, as the session settings are.
fn in_dialog(win: &adw::ApplicationWindow) -> bool {
    gtk::prelude::GtkWindowExt::focus(win)
        .is_some_and(|f| f.ancestor(adw::Dialog::static_type()).is_some())
}

/// The step key moves the cursor in a text being typed, and a slider that has
/// the focus. It is taken before the widgets, some of which would scroll or
/// move the focus with it, and left to those two.
fn step_unless_typing(win: &adw::ApplicationWindow) {
    let keys = gtk::ShortcutController::new();
    keys.set_propagation_phase(gtk::PropagationPhase::Capture);
    for key in Command::Step.accelerators() {
        let w = win.downgrade();
        let step = gtk::CallbackAction::new(move |_, _| {
            let Some(w) = w.upgrade() else {
                return glib::Propagation::Proceed;
            };
            let focus = gtk::prelude::GtkWindowExt::focus(&w);
            let wanted = focus.is_some_and(|f| {
                f.is::<gtk::Text>()
                    || f.is::<gtk::Range>()
                    || f.downcast_ref::<gtk::TextView>()
                        .is_some_and(|view| view.is_editable())
            });
            if wanted {
                return glib::Propagation::Proceed;
            }
            // The window has the action.
            gio::prelude::ActionGroupExt::activate_action(&w, "step", None);
            glib::Propagation::Stop
        });
        keys.add_shortcut(gtk::Shortcut::new(
            gtk::ShortcutTrigger::parse_string(&key),
            Some(step),
        ));
    }
    win.add_controller(keys);
}

/// The CSV exports.
fn export_actions(actions: &Actions, st: &Shared) {
    let win = actions.win;
    for (name, title, kind) in [
        ("rays", s::menu_export_lidar(), FileDialog::ScanCsv),
        (
            "transfers",
            s::menu_export_transfers(),
            FileDialog::TransfersCsv,
        ),
    ] {
        let state = st.clone();
        let w = win.downgrade();
        actions.add(
            name,
            None,
            Box::new(move || {
                if let Some(w) = w.upgrade() {
                    let state = state.clone();
                    choose(&w, &title, kind, move |path| {
                        let csv = {
                            let s = state.borrow();
                            s.run.as_ref().map(|e| {
                                let rays = kind == FileDialog::ScanCsv;
                                e.csv(rays, s.mcu, s.linux, s.analyzer_cursor)
                            })
                        };
                        let Some(csv) = csv else { return };
                        let state = state.clone();
                        off_thread(
                            move || kind.export(path, &csv()),
                            move |written| {
                                if let Err(error) = written {
                                    state.borrow_mut().host.problem = error;
                                }
                            },
                        );
                    });
                }
            }),
        );
    }
}

/// The recording viewer, appearance, about, quit, the menu and its shortcuts.
fn app_actions(actions: &Actions, main: &gtk::MenuButton) {
    let win = actions.win;
    let w = win.downgrade();
    actions.add(
        "viewer",
        None,
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                let uri = gio::File::for_path(sweepersim_gui_shared::viewer()).uri();
                gtk::UriLauncher::new(&uri).launch(Some(&w), gio::Cancellable::NONE, |_| {});
            }
        }),
    );
    let w = win.downgrade();
    actions.add(
        "guide",
        None,
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                let uri = sweepersim_gui_shared::guide_url();
                gtk::UriLauncher::new(&uri).launch(Some(&w), gio::Cancellable::NONE, |_| {});
            }
        }),
    );
    let w = win.downgrade();
    actions.add(
        "about",
        None,
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                let about = adw::AboutDialog::builder()
                    .application_name(&s::app_name())
                    .developer_name("IoT Liberator")
                    .version(sweepersim_gui_shared::VERSION)
                    .copyright(&s::about_copyright("2026"))
                    .license_type(gtk::License::Apache20)
                    .application_icon("org.iot_liberator.SweeperSim")
                    .website(sweepersim_gui_shared::REPOSITORY)
                    .comments(format!(
                        "{}\n\n{}",
                        s::about_family_short(),
                        s::about_license()
                    ))
                    .build();
                let robots: Vec<&str> = robot_model::ROBOTS.iter().map(|r| r.app_title).collect();
                about.add_credit_section(Some(&s::about_robots()), &robots);
                // A file of the package, which the portal opens from a Flatpak.
                const NOTICES: &str = "sweepersim:notices";
                about.add_link(&s::about_notices(), NOTICES);
                let parent = w.downgrade();
                about.connect_activate_link(move |_, uri| {
                    if uri != NOTICES {
                        return false;
                    }
                    let file = gio::File::for_path(sweepersim_gui_shared::notices());
                    let window = parent.upgrade();
                    gtk::FileLauncher::new(Some(&file)).launch(
                        window.as_ref(),
                        gio::Cancellable::NONE,
                        |_| {},
                    );
                    true
                });
                about.present(Some(&w))
            }
        }),
    );
    let w = win.downgrade();
    actions.add(
        "quit",
        Some(Command::Quit),
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                w.close()
            }
        }),
    );
    let m = main.downgrade();
    actions.add(
        "menu",
        Some(Command::MainMenu),
        Box::new(move || {
            if let Some(b) = m.upgrade() {
                b.popup()
            }
        }),
    );
    let w = win.downgrade();
    actions.add(
        "shortcuts",
        Some(Command::Shortcuts),
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                shortcuts_dialog().present(Some(&w))
            }
        }),
    );
}

/// The shortcuts, one to a row, with their keys at the right.
fn shortcuts_dialog() -> adw::Dialog {
    let list = gtk::ListBox::new();
    list.add_css_class("boxed-list");
    list.set_selection_mode(gtk::SelectionMode::None);
    for (keys, what) in shortcuts::listed() {
        let row = adw::ActionRow::builder().title(what).build();
        let keys = gtk::Label::new(Some(&keys));
        keys.add_css_class("dim-label");
        row.add_suffix(&keys);
        list.append(&row);
    }
    let page = adw::Clamp::builder()
        .child(&list)
        .margin_top(12)
        .margin_bottom(18)
        .margin_start(12)
        .margin_end(12)
        .build();
    let content = adw::ToolbarView::new();
    content.add_top_bar(&adw::HeaderBar::new());
    let scrolled = gtk::ScrolledWindow::builder()
        .hscrollbar_policy(gtk::PolicyType::Never)
        .propagate_natural_height(true)
        .child(&page)
        .build();
    content.set_content(Some(&scrolled));
    adw::Dialog::builder()
        .title(s::menu_shortcuts())
        .content_width(420)
        .child(&content)
        .build()
}
