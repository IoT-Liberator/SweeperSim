// SPDX-License-Identifier: Apache-2.0
//! The 3D Model page's choices and the preview's motion.

use crate::{get, Screen};
use naui_winui3::Microsoft::UI::Xaml::Controls::ComboBox;
use windows_core::Result;

impl Screen {
    /// The 3D Model page's choices and the preview's motion.
    pub(crate) fn update_preview(&mut self, delta: f64) -> Result<()> {
        let choice = get::<ComboBox>(&self.root, "Models")?
            .SelectedIndex()?
            .max(0) as usize;
        let idx = std::iter::once(0)
            .chain(
                sweepersim_gui_shared::robot_model::ROBOTS
                    .iter()
                    .map(|r| r.id),
            )
            .nth(choice)
            .unwrap_or(sweepersim_gui_shared::robot_model::MAX_ID);
        if self.stage.camera.model != idx {
            self.stage.camera.model = idx;
            self.stage.camera.preset(0);
            self.preview.reset();
        }
        self.preview.advance(self.stage.camera, &self.sim, delta);
        Ok(())
    }
}
impl Screen {
    /// What the preview of a model that is not running offers.
    pub(crate) fn show_preview_controls(&mut self) -> Result<()> {
        let c = self.stage.camera;
        self.show(
            "BrushPreview",
            sweepersim_gui_shared::robot_model::Preview::active(c, &self.sim),
        )?;
        self.preview.enabled = [self.checked("MainRoll")?, self.checked("SideRoll")?];
        self.preview.slow = self.checked("SlowRoll")?;
        Ok(())
    }
}
