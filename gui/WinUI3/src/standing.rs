// SPDX-License-Identifier: Apache-2.0
//! What stands over the scene while there is no run to show: the session
//! starting, no scene, or why it failed.
use crate::Screen;
use sweepersim_gui_shared::standing;
use windows_core::Result;

impl Screen {
    /// The overlay over the scene while a session starts or one failed to.
    pub(crate) fn show_standing(&self) -> Result<()> {
        let failure = self.host.failure();
        let failure = failure.map(|why| (self.host.lacks_scene(), why));
        let words = standing(self.host.starting(), failure);
        self.show(
            "Standing",
            self.view == crate::panels::SIM && words.is_some(),
        )?;
        let Some(words) = words else { return Ok(()) };
        self.show("Spinner", words.loading)?;
        self.show("StandingWays", !words.loading)?;
        self.block("StandingTitle", &words.title)?;
        self.block("StandingWhy", &words.why)?;
        self.show("StandingWhy", !words.loading)
    }
}
