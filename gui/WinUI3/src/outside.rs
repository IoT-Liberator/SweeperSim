// SPDX-License-Identifier: Apache-2.0
//! What the program opens with others: the recording viewer, the guide and the
//! third-party notices.
use crate::Screen;
use std::path::PathBuf;
use sweepersim_gui_shared::strings as s;

impl Screen {
    /// Open the page that shows a recording, in the person's browser.
    pub(crate) fn open_viewer(&mut self) {
        self.open_file(sweepersim_gui_shared::viewer);
    }

    /// Open the third-party notices in the person's editor.
    pub(crate) fn open_notices(&mut self) {
        self.open_file(sweepersim_gui_shared::notices);
    }

    /// Open the getting-started guide in the person's browser.
    pub(crate) fn open_guide(&mut self) {
        self.open(|| Ok(sweepersim_gui_shared::guide_url().into()));
    }

    fn open_file(&mut self, file: fn() -> PathBuf) {
        self.open(move || {
            let file = file();
            if !file.is_file() {
                return Err(s::error_missing_file(&file.display().to_string()));
            }
            Ok(file.into_os_string())
        });
    }

    /// Hand what `found` finds to Explorer, off the window's thread.
    fn open(
        &mut self,
        found: impl FnOnce() -> Result<std::ffi::OsString, String> + Send + 'static,
    ) {
        self.off_thread(
            move || {
                std::process::Command::new("explorer")
                    .arg(found()?)
                    .spawn()
                    .map(drop)
                    .map_err(|e| e.to_string())
            },
            |screen, opened| {
                if let Err(why) = opened {
                    screen.host.problem = why;
                }
                Ok(())
            },
        );
    }
}
