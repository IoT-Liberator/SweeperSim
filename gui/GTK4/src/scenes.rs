// SPDX-License-Identifier: Apache-2.0
//! The main menu's scene list and what is remembered of the person's choices.
use crate::widgets::off_thread;
use crate::{config_folder, Shared};
use adw::prelude::*;
use gtk::{gio, glib};
use std::{cell::RefCell, path::PathBuf, rc::Rc};
use sweepersim_gui_shared::preferences::{Appearance, Preferences};
use sweepersim_gui_shared::strings as s;

fn file() -> PathBuf {
    Preferences::file_in(&config_folder())
}

/// The name of an appearance in the menu's action.
fn id(appearance: Appearance) -> &'static str {
    match appearance {
        Appearance::System => "system",
        Appearance::Light => "light",
        Appearance::Dark => "dark",
    }
}

fn apply(appearance: Appearance) {
    adw::StyleManager::default().set_color_scheme(match appearance {
        Appearance::Light => adw::ColorScheme::ForceLight,
        Appearance::Dark => adw::ColorScheme::ForceDark,
        Appearance::System => adw::ColorScheme::Default,
    });
}

#[derive(Clone)]
pub(crate) struct Scenes {
    kept: Rc<RefCell<Preferences>>,
    /// The submenu of scenes, and the section that takes the current one off.
    pub(crate) list: gio::Menu,
    pub(crate) removal: gio::Menu,
    scene: gio::SimpleAction,
    appearance: gio::SimpleAction,
    state: Shared,
}

impl Scenes {
    pub(crate) fn new(win: &adw::ApplicationWindow, state: &Shared) -> Self {
        let string = Some(glib::VariantTy::STRING);
        let scene = gio::SimpleAction::new_stateful("scene", string, &"".to_variant());
        let appearance =
            gio::SimpleAction::new_stateful("appearance", string, &"system".to_variant());
        let forget = gio::SimpleAction::new("forget-scene", None);
        for action in [&scene, &appearance, &forget] {
            win.add_action(action);
        }
        let this = Self {
            kept: Default::default(),
            list: gio::Menu::new(),
            removal: gio::Menu::new(),
            scene,
            appearance,
            state: state.clone(),
        };
        let st = state.clone();
        this.scene.connect_activate(move |_, chosen| {
            let Some(path) = chosen.and_then(|v| v.str()) else {
                return;
            };
            let mut s = st.borrow_mut();
            let mut cfg = s.host.settings.clone();
            cfg.scene = path.into();
            s.restart(cfg);
        });
        let scenes = this.clone();
        this.appearance.connect_activate(move |action, chosen| {
            let Some(chosen) = chosen else { return };
            let wanted = Appearance::ALL
                .into_iter()
                .find(|&a| Some(id(a)) == chosen.str())
                .unwrap_or_default();
            apply(wanted);
            action.set_state(chosen);
            scenes.kept.borrow_mut().appearance = wanted;
            scenes.save();
        });
        let scenes = this.clone();
        forget.connect_activate(move |_, _| {
            let current = scenes.state.borrow().host.settings.scene.clone();
            scenes.kept.borrow_mut().forget(&current);
            scenes.save();
            scenes.show();
        });
        let scenes = this.clone();
        off_thread(
            || Preferences::load(&file()),
            move |kept| {
                apply(kept.appearance);
                scenes.state.borrow_mut().host.chosen = kept.chosen.clone();
                scenes
                    .appearance
                    .set_state(&id(kept.appearance).to_variant());
                *scenes.kept.borrow_mut() = kept;
                scenes.opened();
            },
        );
        this
    }

    /// A session has started: remember its scene if it came from a file.
    pub(crate) fn opened(&self) {
        // What the settings applied for this session.
        let chosen = self.state.borrow().host.chosen.clone();
        if self.kept.borrow().chosen != chosen {
            self.kept.borrow_mut().chosen = chosen;
            self.save();
        }
        let found = {
            let state = self.state.borrow();
            let run = state.run.as_ref();
            run.map(|run| (run.config.scene.clone(), run.scene.name.clone()))
        };
        if let Some((path, name)) = found {
            let before = self.kept.borrow().clone();
            self.kept.borrow_mut().remember(&path, name.as_deref());
            if *self.kept.borrow() != before {
                self.save();
            }
        }
        self.show();
    }

    fn save(&self) {
        let kept = self.kept.borrow().clone();
        off_thread(
            move || kept.save(&file()),
            |saved| {
                if let Err(why) = saved {
                    eprintln!("{why}");
                }
            },
        );
    }

    /// List the scenes, the one in use checked.
    fn show(&self) {
        let current = self.state.borrow().host.settings.scene.clone();
        self.list.remove_all();
        self.removal.remove_all();
        for scene in self.kept.borrow().scenes() {
            let item = gio::MenuItem::new(Some(&scene.title), None);
            let path = scene.path.to_string_lossy().to_variant();
            item.set_action_and_target_value(Some("win.scene"), Some(&path));
            self.list.append_item(&item);
            if scene.removable && scene.path == current {
                self.removal
                    .append(Some(&s::menu_remove_from_list()), Some("win.forget-scene"));
            }
        }
        self.list.append_section(None, &self.removal);
        self.scene
            .set_state(&current.to_string_lossy().to_variant());
    }
}
