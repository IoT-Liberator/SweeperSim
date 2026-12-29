// SPDX-License-Identifier: Apache-2.0
//! The main menu, the window's actions and their shortcuts.

use crate::controls::{choose, settings};
use crate::inspector::inspector_action;
use crate::widgets::off_thread;
use crate::Shared;
use adw::prelude::*;
use gtk::{gio, glib};
use std::cell::Cell;
use sweepersim_gui_shared::parts::{self, Item, Removable};
use sweepersim_gui_shared::shortcuts;
use sweepersim_gui_shared::strings as s;

pub fn menu(
    app: &adw::Application,
    win: &adw::ApplicationWindow,
    st: &Shared,
    pages: &adw::ViewStack,
    side: &adw::OverlaySplitView,
) -> (gtk::MenuButton, PartsMenu) {
    let parts = PartsMenu::new(win, st);
    let main = gtk::MenuButton::builder()
        .icon_name("open-menu-symbolic")
        .tooltip_text(&s::menu_main_tip(&shortcuts::label(shortcuts::MAIN_MENU)))
        .menu_model(&items(&parts.section))
        .build();
    let actions = Actions { app, win };
    session_actions(&actions, st, pages, side);
    export_actions(&actions, st);
    app_actions(&actions, &main);
    (main, parts)
}

/// The menu's items by what they are about: the session, the robot, recordings,
/// the look, and the application.
fn items(robot: &gio::Menu) -> gio::Menu {
    let menu = gio::Menu::new();
    menu.append_section(
        None,
        &section(&[
            ("open", s::menu_open_scene()),
            ("settings", s::menu_session_settings()),
            ("stop", s::menu_stop_session()),
        ]),
    );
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
    fn add(&self, name: &str, key: &str, f: Box<dyn Fn()>) {
        let Actions { app, win } = self;
        let action = gio::SimpleAction::new(name, None);
        action.connect_activate(move |_, _| f());
        win.add_action(&action);
        let id = format!("win.{name}");
        if !key.is_empty() {
            app.set_accels_for_action(&id, &[key]);
        }
    }
}

/// Views, physical keys, the session and its run.
fn session_actions(
    actions: &Actions,
    st: &Shared,
    pages: &adw::ViewStack,
    side: &adw::OverlaySplitView,
) {
    let win = actions.win;
    for (name, key) in [
        ("sim", shortcuts::SIMULATION),
        ("focus", shortcuts::MCU_FOCUS),
        ("model", shortcuts::MODEL_3D),
        ("physics", shortcuts::PHYSICS),
    ] {
        let p = pages.clone();
        actions.add(name, key, Box::new(move || p.set_visible_child_name(name)));
    }
    for (ch, key) in [
        ('A', shortcuts::PANEL_KEY_A),
        ('B', shortcuts::PANEL_KEY_B),
        ('C', shortcuts::PANEL_KEY_C),
    ] {
        let s = st.clone();
        actions.add(
            &format!("key-{ch}"),
            key,
            Box::new(move || s.borrow_mut().key(ch)),
        );
    }
    let s = st.clone();
    let w = win.downgrade();
    actions.add(
        "open",
        shortcuts::OPEN_SCENE,
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                let state = s.clone();
                choose(&w, &s::open_panel_title(), false, false, move |path| {
                    let mut s = state.borrow_mut();
                    let mut cfg = s.settings.clone();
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
        shortcuts::SESSION_SETTINGS,
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                settings(&s, &w)
            }
        }),
    );
    // Checked while the column is there.
    win.add_action(&gio::PropertyAction::new("sidebar", side, "show-sidebar"));
    actions
        .app
        .set_accels_for_action("win.sidebar", &[shortcuts::ROBOT_SIDEBAR]);
    let inspector = inspector_action(st, win);
    actions.add(
        "inspect",
        shortcuts::INSPECTOR,
        Box::new(move || inspector.emit_clicked()),
    );
    let s = st.clone();
    let w = win.downgrade();
    actions.add(
        "play",
        "",
        Box::new(move || {
            // Not while a dialog is in front, as the session settings are.
            let in_dialog = w
                .upgrade()
                .and_then(|w| gtk::prelude::GtkWindowExt::focus(&w))
                .is_some_and(|f| f.ancestor(adw::Dialog::static_type()).is_some());
            if !in_dialog {
                s.borrow_mut().play()
            }
        }),
    );
    run_on_space(win);
    let s = st.clone();
    actions.add(
        "step",
        shortcuts::STEP,
        Box::new(move || s.borrow_mut().advance()),
    );
    let s = st.clone();
    actions.add(
        "restart",
        shortcuts::RESTART,
        Box::new(move || {
            let mut s = s.borrow_mut();
            let opt = s.settings.clone();
            s.restart(opt)
        }),
    );
    let s = st.clone();
    actions.add(
        "stop",
        shortcuts::STOP,
        Box::new(move || s.borrow_mut().stop()),
    );
}

/// An application accelerator would take Space before the focused widget does.
/// This one acts only on a key that nothing else wanted: a text field types it
/// and a focused button or switch is pressed.
fn run_on_space(win: &adw::ApplicationWindow) {
    let keys = gtk::ShortcutController::new();
    keys.add_shortcut(gtk::Shortcut::new(
        gtk::ShortcutTrigger::parse_string(shortcuts::RUN_PAUSE),
        Some(gtk::NamedAction::new("win.play")),
    ));
    win.add_controller(keys);
}

/// The CSV exports.
fn export_actions(actions: &Actions, st: &Shared) {
    let win = actions.win;
    for (name, title, rays) in [
        ("rays", s::menu_export_lidar(), true),
        ("transfers", s::menu_export_transfers(), false),
    ] {
        let state = st.clone();
        let w = win.downgrade();
        actions.add(
            name,
            "",
            Box::new(move || {
                if let Some(w) = w.upgrade() {
                    let state = state.clone();
                    choose(&w, &title, false, true, move |path| {
                        let data = {
                            let s = state.borrow();
                            s.run
                                .as_ref()
                                .map(|e| e.csv(rays, s.mcu, s.linux, s.review))
                        };
                        let Some(data) = data else { return };
                        let state = state.clone();
                        off_thread(
                            // The dialog has asked before it names a file that is there.
                            move || std::fs::write(path, data),
                            move |written| {
                                if let Err(error) = written {
                                    state.borrow_mut().problem = s::error_csv(&error.to_string());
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
        "",
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                let uri = gio::File::for_path(
                    sweepersim_gui_shared::root().join("tools/telemetry/telemetry-view.html"),
                )
                .uri();
                gtk::UriLauncher::new(&uri).launch(Some(&w), gio::Cancellable::NONE, |_| {});
            }
        }),
    );
    let appearance = gio::SimpleAction::new_stateful(
        "appearance",
        Some(glib::VariantTy::STRING),
        &"system".to_variant(),
    );
    appearance.connect_activate(|action, chosen| {
        let Some(chosen) = chosen else { return };
        adw::StyleManager::default().set_color_scheme(match chosen.str() {
            Some("light") => adw::ColorScheme::ForceLight,
            Some("dark") => adw::ColorScheme::ForceDark,
            _ => adw::ColorScheme::Default,
        });
        action.set_state(chosen);
    });
    win.add_action(&appearance);
    let w = win.downgrade();
    actions.add(
        "about",
        "",
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                adw::AboutDialog::builder()
                    .application_name(&s::app_name())
                    .developer_name("IoT Liberator")
                    .version(sweepersim_gui_shared::VERSION)
                    .copyright(&s::about_copyright("2026"))
                    .license_type(gtk::License::Apache20)
                    .application_icon("org.iot_liberator.SweeperSim")
                    .build()
                    .present(Some(&w))
            }
        }),
    );
    let w = win.downgrade();
    actions.add(
        "quit",
        shortcuts::QUIT,
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                w.close()
            }
        }),
    );
    let m = main.downgrade();
    actions.add(
        "menu",
        shortcuts::MAIN_MENU,
        Box::new(move || {
            if let Some(b) = m.upgrade() {
                b.popup()
            }
        }),
    );
    let w = win.downgrade();
    actions.add(
        "shortcuts",
        shortcuts::SHORTCUTS,
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                let view = [
                    shortcuts::SIMULATION,
                    shortcuts::MCU_FOCUS,
                    shortcuts::MODEL_3D,
                    shortcuts::PHYSICS,
                ];
                let panel = [
                    shortcuts::PANEL_KEY_A,
                    shortcuts::PANEL_KEY_B,
                    shortcuts::PANEL_KEY_C,
                ];
                // `Ctrl+1 / 2 / 3`: the modifier once for a run of keys.
                let row = |keys: &[&str]| {
                    let rest = keys[1..].iter().map(|k| shortcuts::key(k));
                    std::iter::once(shortcuts::label(keys[0]))
                        .chain(rest)
                        .collect::<Vec<_>>()
                        .join(" / ")
                };
                let one = shortcuts::label;
                let body = [
                    (one(shortcuts::RUN_PAUSE), s::cmd_run_or_pause()),
                    (one(shortcuts::STEP), s::cmd_step()),
                    (one(shortcuts::RESTART), s::cmd_reset()),
                    (one(shortcuts::STOP), s::cmd_stop()),
                    (row(&view), s::shortcut_switch_view()),
                    (one(shortcuts::ROBOT_SIDEBAR), s::shortcut_robot_sidebar()),
                    (one(shortcuts::INSPECTOR), s::inspector_short()),
                    (row(&panel), s::shortcut_physical_keys()),
                    (one(shortcuts::OPEN_SCENE), s::open_panel_title()),
                    (one(shortcuts::SESSION_SETTINGS), s::settings_title()),
                    (one(shortcuts::MAIN_MENU), s::menu_main()),
                ]
                .map(|(key, what)| format!("{key}    {what}"))
                .join("\n");
                let dialog = adw::AlertDialog::builder()
                    .heading(&s::menu_shortcuts())
                    .body(&body)
                    .build();
                dialog.add_response("ok", &s::btn_close());
                dialog.present(Some(&w))
            }
        }),
    );
}
