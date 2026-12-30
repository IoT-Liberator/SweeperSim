// SPDX-License-Identifier: Apache-2.0
//! The 3D Model page's choices and the preview's motion.

use crate::{get, Screen};
use naui_winui3::Microsoft::UI::Xaml::Controls::ComboBox;
use sweepersim_gui_shared::robot_model::Preset;
use sweepersim_gui_shared::{robot_model, strings as s};
use windows_core::Result;

impl Screen {
    /// The 3D Model page's choices and the preview's motion.
    pub(crate) fn update_preview(&mut self, delta: f64) -> Result<()> {
        // While a run goes on the view follows it.
        let picker = get::<ComboBox>(&self.root, "Models")?;
        if self.sim.running() && picker.SelectedIndex()? != 0 {
            picker.SetSelectedIndex(0)?;
        }
        let choice = picker.SelectedIndex()?.max(0) as usize;
        let idx = robot_model::picked(choice);
        if self.stage.camera.model != idx {
            self.stage.camera.model = idx;
            self.stage.camera.preset(Preset::Fit);
            self.preview.reset();
        }
        self.preview.advance(self.stage.camera, &self.sim, delta);
        Ok(())
    }
}
impl Screen {
    /// The words around the model: its picker or its run's robot, the zoom,
    /// and what is shown.
    pub(crate) fn show_model_readout(&mut self) -> Result<()> {
        let going = self.sim.running();
        self.show("Models", !going)?;
        self.show("ModelName", going)?;
        self.block(
            "ModelName",
            &robot_model::name_of(self.sim.config.robot_value()),
        )?;
        let camera = self.stage.camera;
        self.block("ModelPercent", &camera.percent())?;
        let drawn = robot_model::drawn(camera, Some(&self.sim));
        if let Some(Ok(model)) = robot_model::shared(drawn, None) {
            let said = model.readout(robot_model::run_of_drawn(camera, Some(&self.sim)));
            let mut words = vec![said.status];
            words.extend(said.figures);
            words.extend(said.note);
            words.push(s::view_hint());
            self.block("ModelCaption", &words.join("   ·   "))?;
        }
        Ok(())
    }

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

impl Screen {
    /// The buttons that turn and zoom the 3D Model; false for any other command.
    pub(crate) fn click_model(&mut self, cmd: &str) -> Result<bool> {
        match cmd {
            "Top" => self.stage.camera.preset(Preset::Top),
            "Under" => self.stage.camera.preset(Preset::Under),
            "Label" if self.stage.has_plate() => self.stage.camera.preset(Preset::Label),
            "Fit" => self.stage.camera.preset(Preset::Fit),
            "RotateLeft" => self.stage.camera.turn(-1, 0),
            "RotateRight" => self.stage.camera.turn(1, 0),
            "TiltUp" => self.stage.camera.turn(0, 1),
            "TiltDown" => self.stage.camera.turn(0, -1),
            "ModelMinus" => self.stage.camera.scale(0.8),
            "ModelPlus" => self.stage.camera.scale(1.25),
            _ => return Ok(false),
        }
        Ok(true)
    }
}
