// SPDX-License-Identifier: Apache-2.0
//! The Simulation page: the scene, the robot's card and the telemetry.

use crate::{get, Screen};
use naui_winui3::Microsoft::UI::Xaml::Automation::AutomationProperties;
use naui_winui3::Microsoft::UI::Xaml::Controls::Grid;
use naui_winui3::Microsoft::UI::Xaml::UIElement;
use naui_winui3::Microsoft::UI::Xaml::Visibility;
use sweepersim_gui_shared::diagrams;
use windows_core::Result;
use windows_core::HSTRING;

impl Screen {
    /// The button that opens the comparison sits in the robot map's title bar.
    pub(crate) fn place_compare(&self, sim: bool) -> Result<()> {
        use naui_winui3::Microsoft::UI::Xaml::{FrameworkElement, Thickness};
        let surface = get::<Grid>(&self.root, "Surface")?;
        let open = self.comparing()?;
        let inset = diagrams::inset(&self.sim, surface.ActualWidth()?, surface.ActualHeight()?)
            .filter(|_| sim && self.scene_view.map == 0 && !open);
        if let Some((left, top, width, _)) = inset {
            get::<FrameworkElement>(&self.root, "CompareOpen")?.SetMargin(Thickness {
                Left: left + width - 84.,
                Top: top + 3.,
                Right: 0.,
                Bottom: 0.,
            })?;
        }
        self.show("CompareOpen", inset.is_some())?;
        if !sim {
            self.show("Compare", false)?;
        }
        Ok(())
    }
    pub(crate) fn comparing(&self) -> Result<bool> {
        Ok(get::<UIElement>(&self.root, "Compare")?.Visibility()? == Visibility::Visible)
    }
}
impl Screen {
    /// The robot\x27s card and the telemetry tiles.
    pub(crate) fn show_simulation(&self) -> Result<()> {
        use naui_winui3::Microsoft::UI::Xaml::FrameworkElement;
        // The sensor drawing grows with the robot's labels.
        get::<FrameworkElement>(&self.root, "Twin")?.SetHeight(
            sweepersim_gui_shared::diagrams::twin_height(&self.sim.geometry).max(218.),
        )?;
        self.block(
            "RobotTitle",
            &format!(
                "{}  ·  {}",
                sweepersim_gui_shared::robot_model::title(
                    self.sim
                        .motion
                        .latest
                        .model
                        .clamp(1, sweepersim_gui_shared::robot_model::MAX_ID)
                ),
                self.sim.phase()
            ),
        )?;
        AutomationProperties::SetName(
            &get::<Grid>(&self.root, "Twin")?,
            &HSTRING::from(self.sim.sensor_summary()),
        )?;
        for (i, (a, b)) in self.sim.tiles().iter().enumerate() {
            self.block(&format!("Value{i}"), a)?;
            self.block(&format!("Detail{i}"), b)?;
        }
        Ok(())
    }
}
