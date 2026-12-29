// SPDX-License-Identifier: Apache-2.0
//! What stands over the scene while there is no run to show: the session
//! starting, no scene, or why it failed.
use crate::widgets::{bx, label, pad};
use crate::State;
use adw::prelude::*;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use sweepersim_gui_shared::strings as s;

pub(crate) struct Standing {
    pub(crate) card: gtk::Box,
    spinner: adw::Spinner,
    title: gtk::Label,
    why: gtk::Label,
    ways: gtk::Box,
}

impl Standing {
    pub(crate) fn new() -> Self {
        let card = bx(V, 8);
        card.add_css_class("card");
        card.add_css_class("over-scene");
        card.set_halign(gtk::Align::Center);
        card.set_valign(gtk::Align::Center);
        card.set_visible(false);
        let inside = bx(V, 8);
        pad(&inside, 24);
        let spinner = adw::Spinner::new();
        spinner.set_size_request(32, 32);
        let title = label("", "title-2");
        let why = label("", "secondary");
        why.set_wrap(true);
        why.set_max_width_chars(48);
        for text in [&title, &why] {
            text.set_xalign(0.5);
            text.set_justify(gtk::Justification::Center);
        }
        let ways = bx(H, 8);
        ways.set_halign(gtk::Align::Center);
        for (action, title) in [
            ("win.open", s::menu_open_scene()),
            ("win.settings", s::scene_choose_robot()),
        ] {
            let button = gtk::Button::with_label(&title);
            button.set_action_name(Some(action));
            ways.append(&button);
        }
        for widget in [spinner.upcast_ref::<gtk::Widget>(), title.upcast_ref()] {
            inside.append(widget);
        }
        inside.append(&why);
        inside.append(&ways);
        card.append(&inside);
        Self {
            card,
            spinner,
            title,
            why,
            ways,
        }
    }

    pub(crate) fn show(&self, state: &State) {
        let loading = state.opening.is_some();
        let failed = !loading && state.run.is_none() && !state.problem.is_empty();
        self.card.set_visible(loading || failed);
        self.spinner.set_visible(loading);
        self.ways.set_visible(failed);
        let (title, why) = if loading {
            (s::scene_loading(), "")
        } else if state.lacks_scene {
            (s::status_no_scene(), state.problem.as_str())
        } else {
            (s::error_run_failed(), state.problem.as_str())
        };
        if self.title.label() != title {
            self.title.set_label(&title);
        }
        if self.why.label() != why {
            self.why.set_label(why);
        }
        self.why.set_visible(!why.is_empty());
    }
}
