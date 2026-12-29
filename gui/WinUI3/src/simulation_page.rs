// SPDX-License-Identifier: Apache-2.0
//! The Simulation page: the scene, the robot's card and the telemetry.

use crate::{get, Screen};
use naui_winui3::Microsoft::UI::Xaml::Automation::AutomationProperties;
use naui_winui3::Microsoft::UI::Xaml::Controls::Grid;
use naui_winui3::Microsoft::UI::Xaml::UIElement;
use naui_winui3::Microsoft::UI::Xaml::Visibility;
use sweepersim_gui_shared::drawing;
use windows_core::Result;
use windows_core::HSTRING;

impl Screen {
    /// The button that opens the comparison sits in the robot map's title bar.
    pub(crate) fn place_compare(&self, sim: bool) -> Result<()> {
        use naui_winui3::Microsoft::UI::Xaml::{FrameworkElement, Thickness};
        let surface = get::<Grid>(&self.root, "Surface")?;
        let open = self.comparing()?;
        let inset = drawing::inset(&self.sim, surface.ActualWidth()?, surface.ActualHeight()?)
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
    pub(crate) fn show_robot_column(&self) -> Result<()> {
        use naui_winui3::Microsoft::UI::Xaml::FrameworkElement;
        // The sensor drawing grows with the robot's labels.
        get::<FrameworkElement>(&self.root, "Twin")?
            .SetHeight(sweepersim_gui_shared::drawing::twin_height(&self.sim.geometry).max(218.))?;
        self.block("RobotTitle", &self.sim.column_title())?;
        AutomationProperties::SetName(
            &get::<Grid>(&self.root, "Twin")?,
            &HSTRING::from(self.sim.sensor_summary()),
        )?;
        let titles = sweepersim_gui_shared::readouts::tile_titles(self.sim.parts.motor_controller);
        self.block("ImuTitle", &titles[4])?;
        for (i, tile) in self.sim.tiles().iter().enumerate() {
            self.block(&format!("Value{i}"), tile.shown())?;
            self.block(&format!("Detail{i}"), &tile.note)?;
            let help = tile
                .help
                .clone()
                .unwrap_or_else(|| format!("{}, {}", tile.shown(), tile.note));
            let grid = get::<Grid>(&self.root, &format!("Tile{i}"))?;
            // Set anew, a tooltip closes: only when it says something else.
            if self.told.borrow()[i] != help {
                crate::panels::tooltip(&grid, Some(&help))?;
                self.told.borrow_mut()[i] = help;
            }
        }
        Ok(())
    }
}
