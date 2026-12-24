// SPDX-License-Identifier: Apache-2.0
//! The Mechanics page: the preview's motion and the physics history.

use crate::scene_canvas;
use crate::{get, Screen};
use naui_core::Painter;
use naui_winui3::Microsoft::UI::Xaml::Controls::ComboBox;
use sweepersim_gui_shared::diagrams;
use sweepersim_gui_shared::HZ;
use windows_core::Result;

impl Screen {
    /// The Mechanics page's choices and the preview's motion.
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
        let subject = get::<ComboBox>(&self.root, "Subject")?
            .SelectedIndex()?
            .clamp(0, 2) as usize;
        if self.stage.camera.model != idx {
            self.stage.camera.model = idx;
            self.stage.camera.preset(0);
            self.preview.reset();
        }
        if self.stage.camera.subject != subject {
            self.stage.camera.subject = subject;
            self.stage.camera.preset(0);
        }
        self.preview.advance(self.stage.camera, &self.sim, delta);
        Ok(())
    }
}
impl Screen {
    pub(crate) fn history_plots(&self, p: &mut Painter) {
        let (w, h) = (p.width(), p.height());
        let plots = self
            .sim
            .plots(self.history, 5 * HZ as u64, w.max(2.) as usize);
        diagrams::history(&mut scene_canvas::Fluent(p, self.dark()), &plots, w, h)
    }
}
impl Screen {
    /// What the preview of a model that is not running offers.
    pub(crate) fn show_preview_controls(&mut self) -> Result<()> {
        let c = self.stage.camera;
        self.show(
            "BrushPreview",
            sweepersim_gui_shared::robot_model::Preview::active(c, &self.sim)
                && c.subject != 2
                && !self.chart,
        )?;
        self.preview.enabled = [self.checked("MainRoll")?, self.checked("SideRoll")?];
        self.preview.slow = self.checked("SlowRoll")?;
        Ok(())
    }
}
