// SPDX-License-Identifier: Apache-2.0
//! A file dropped on the window or named on the command line: a scene opens, a
//! robot's description is offered in the session settings.
use crate::setup::settings;
use crate::widgets::off_thread;
use crate::Shared;
use adw::prelude::*;
use gtk::gdk;
use sweepersim_gui_shared::{catalog, OpenedFile};

/// Take files dropped on the window.
pub(crate) fn drop_target(state: &Shared, win: &adw::ApplicationWindow, pages: &adw::ViewStack) {
    let target = gtk::DropTarget::new(gdk::FileList::static_type(), gdk::DragAction::COPY);
    let (state, pages, window) = (state.clone(), pages.clone(), win.downgrade());
    target.connect_drop(move |_, value, _, _| {
        let Some(win) = window.upgrade() else {
            return false;
        };
        let Ok(files) = value.get::<gdk::FileList>() else {
            return false;
        };
        let paths = files.files().into_iter().filter_map(|file| file.path());
        match OpenedFile::dropped(paths) {
            Some(Ok(file)) => open(&state, &win, &pages, file),
            Some(Err(why)) => {
                state.borrow_mut().host.problem = why;
                true
            }
            None => false,
        }
    });
    win.add_controller(target);
}

/// False while a dialog is in front, which the file is not for.
pub(crate) fn open(
    state: &Shared,
    win: &adw::ApplicationWindow,
    pages: &adw::ViewStack,
    file: OpenedFile,
) -> bool {
    if win.visible_dialog().is_some() {
        return false;
    }
    match file {
        OpenedFile::Scene(path) => {
            pages.set_visible_child_name("sim");
            state.borrow_mut().open_scene(path);
        }
        OpenedFile::Robot(path) => {
            let value = path.to_string_lossy().into_owned();
            let (state, window) = (state.clone(), win.downgrade());
            let read = value.clone();
            off_thread(
                move || catalog::read(&read),
                move |read| {
                    let Some(win) = window.upgrade() else { return };
                    match read {
                        Ok(()) if win.visible_dialog().is_none() => {
                            settings(&state, &win, Some(&value));
                        }
                        Ok(()) => {}
                        Err(why) => state.borrow_mut().host.problem = why,
                    }
                },
            );
        }
    }
    true
}
