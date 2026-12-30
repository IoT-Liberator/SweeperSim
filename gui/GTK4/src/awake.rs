// SPDX-License-Identifier: Apache-2.0
//! Holds off the computer's sleep while a run goes on; the display may sleep.
//! Under Flatpak the request goes through the portal.
use adw::prelude::*;
use sweepersim_gui_shared::strings as s;

#[derive(Default)]
pub(crate) struct Awake {
    /// The cookie of the request in force.
    held: Option<u32>,
}

impl Awake {
    pub(crate) fn hold(
        &mut self,
        app: &adw::Application,
        win: &adw::ApplicationWindow,
        wanted: bool,
    ) {
        match self.held {
            None if wanted => {
                let cookie = app.inhibit(
                    Some(win),
                    gtk::ApplicationInhibitFlags::SUSPEND,
                    Some(&s::speed_awake_reason()),
                );
                // Zero says that the desktop took no request; asked again, it
                // would answer the same.
                self.held = Some(cookie);
            }
            Some(cookie) if !wanted => {
                if cookie != 0 {
                    app.uninhibit(cookie);
                }
                self.held = None;
            }
            _ => {}
        }
    }
}
