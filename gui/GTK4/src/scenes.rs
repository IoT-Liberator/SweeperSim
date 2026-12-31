// SPDX-License-Identifier: Apache-2.0
//! The main menu's scene list and what is remembered of the person's choices.
use crate::Shared;
use adw::prelude::*;
use gtk::{gio, glib};
use std::{cell::RefCell, path::Path, rc::Rc, sync::Arc};
use sweepersim_gui_shared::preferences::{Appearance, Frame, Preferences, Saver};
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::Session;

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
    /// None where nothing is to be remembered.
    saver: Option<Arc<Saver>>,
    /// The submenu of scenes, and the section that takes the current one off.
    pub(crate) list: gio::Menu,
    pub(crate) removal: gio::Menu,
    scene: gio::SimpleAction,
    appearance: gio::SimpleAction,
    state: Shared,
}

impl Scenes {
    pub(crate) fn new(
        win: &adw::ApplicationWindow,
        state: &Shared,
        kept: Preferences,
        saver: Option<Arc<Saver>>,
    ) -> Self {
        let string = Some(glib::VariantTy::STRING);
        let scene = gio::SimpleAction::new_stateful("scene", string, &"".to_variant());
        state.borrow_mut().host.chosen = kept.chosen.clone();
        apply(kept.appearance);
        let chosen = id(kept.appearance).to_variant();
        let appearance = gio::SimpleAction::new_stateful("appearance", string, &chosen);
        let forget = gio::SimpleAction::new("forget-scene", None);
        for action in [&scene, &appearance, &forget] {
            win.add_action(action);
        }
        let this = Self {
            kept: Rc::new(RefCell::new(kept)),
            saver,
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
            st.borrow_mut().open_scene(path.into());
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
        this.opened();
        this
    }

    /// A session has started: remember its scene if it came from a file.
    /// Why what was to be remembered could not be written; once.
    pub(crate) fn failure(&self) -> Option<String> {
        self.saver.as_ref().and_then(|saver| saver.failure())
    }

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
            let document = self.kept.borrow_mut().remember(&path, name.as_deref());
            if *self.kept.borrow() != before {
                self.save();
                if let Some(file) = document {
                    self.note_recent(&file);
                }
            }
        }
        self.show();
    }

    /// What the scene says before the first run ever, which is remembered
    /// once it is over.
    pub(crate) fn first_run(&self, run: &Session) -> Option<String> {
        let mut used = self.kept.borrow().used;
        if !used && run.ends_first_run() {
            used = true;
            self.kept.borrow_mut().used = true;
            self.save();
        }
        run.first_run_hint(used)
    }

    /// Put a scene of the person's among the desktop's recent documents.
    fn note_recent(&self, file: &Path) {
        if self.saver.is_none() {
            return;
        }
        let uri = gio::File::for_path(file).uri();
        // Told in full, GTK has nothing to ask the disk about the file.
        let data = gtk::RecentData::new(
            None,
            None,
            "application/json",
            "SweeperSim",
            "sweepersim-gtk %f",
            &[],
            false,
        );
        gtk::RecentManager::default().add_full(&uri, &data);
    }

    /// Note the window as it is closed.
    pub(crate) fn remember_window(&self, win: &adw::ApplicationWindow) {
        // GTK keeps the size the window has while it is not maximised.
        let frame = Frame {
            width: win.default_width().into(),
            height: win.default_height().into(),
            maximized: win.is_maximized(),
        };
        self.kept.borrow_mut().window = Some(frame);
        self.save();
    }

    fn save(&self) {
        if let Some(saver) = &self.saver {
            saver.save(&self.kept.borrow());
        }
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
