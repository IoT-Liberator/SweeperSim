// SPDX-License-Identifier: Apache-2.0
//! The Simulation page: the scene, the robot's card and the telemetry.

use crate::{get, Screen};
use naui_winui3::Microsoft::UI::Xaml::Automation::AutomationProperties;
use naui_winui3::Microsoft::UI::Xaml::Controls::{Control, FontIcon, Grid};
use naui_winui3::Microsoft::UI::Xaml::UIElement;
use naui_winui3::Microsoft::UI::Xaml::Visibility;
use sweepersim_gui_shared::choices;
use sweepersim_gui_shared::drawing;
use sweepersim_gui_shared::scene_view::MAP_BESIDE_SCENE;
use sweepersim_gui_shared::strings as s;
use windows_core::Result;
use windows_core::HSTRING;

impl Screen {
    /// The buttons that open the comparison and fold the card of the robot's
    /// map sit at the end of its title.
    pub(crate) fn place_map_card(&mut self, sim: bool) -> Result<()> {
        use naui_winui3::Microsoft::UI::Xaml::{FrameworkElement, Thickness};
        let surface = get::<Grid>(&self.root, "Surface")?;
        let open = self.comparing()?;
        let view = self.scene_view;
        let size = (surface.ActualWidth()?, surface.ActualHeight()?);
        let card = drawing::inset(&self.sim, view, size.0, size.1)
            .filter(|_| sim && self.sim.parts.map_mode(view.map) == MAP_BESIDE_SCENE && !open);
        if let Some((left, top, width, _)) = card {
            for (name, from_end) in [("CompareOpen", 60.), ("CollapseMap", 32.)] {
                get::<FrameworkElement>(&self.root, name)?.SetMargin(Thickness {
                    Left: left + width - from_end,
                    Top: top + 3.,
                    Right: 0.,
                    Bottom: 0.,
                })?;
            }
        }
        self.show("CompareOpen", card.is_some())?;
        self.show("CollapseMap", card.is_some())?;
        get::<Control>(&self.root, "CompareOpen")?.SetIsEnabled(!self.sim.config.bench())?;
        let (glyph, words) = if view.map_collapsed {
            ("\u{e70e}", s::map_show())
        } else {
            ("\u{e70d}", s::map_hide())
        };
        get::<FontIcon>(&self.root, "CollapseIcon")?.SetGlyph(&HSTRING::from(glyph))?;
        let collapse = get::<UIElement>(&self.root, "CollapseMap")?;
        AutomationProperties::SetName(&collapse, &HSTRING::from(&words))?;
        self.tooltip("CollapseMap", &words)?;
        if !sim {
            self.show("Compare", false)?;
        } else if open {
            self.show_comparison()?;
        }
        Ok(())
    }
    /// The words around the comparison's maps.
    fn show_comparison(&mut self) -> Result<()> {
        self.sim.want_ideal_scan();
        let said = self.sim.comparison();
        let mut notes = vec![said.alignment];
        notes.extend(said.notes);
        self.block("CompareFigures", &said.figures)?;
        self.block("CompareNotes", &notes.join("\n"))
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
        let titles = sweepersim_gui_shared::readouts::tile_titles(self.sim.board.get("imu"), true);
        self.block("ImuTitle", &titles[4])?;
        let tiles = self.sim.tiles();
        // Without a scanner the last tile takes the room of two.
        let scanner = tiles.len() > 5;
        self.show("Tile5", scanner)?;
        Grid::SetColumnSpan(
            &get::<FrameworkElement>(&self.root, "Tile4")?,
            if scanner { 1 } else { 2 },
        )?;
        for (i, tile) in tiles.iter().enumerate() {
            self.block(&format!("Value{i}"), tile.shown())?;
            self.block(&format!("Detail{i}"), &tile.note)?;
            let help = tile.hover_text();
            let grid = get::<Grid>(&self.root, &format!("Tile{i}"))?;
            // Set anew, a tooltip closes: only when it says something else.
            if self.tile_help.borrow()[i] != help {
                crate::panels::tooltip(&grid, Some(&help))?;
                self.tile_help.borrow_mut()[i] = help;
            }
        }
        Ok(())
    }
}

impl Screen {
    /// The buttons over the scene; false for any other command.
    pub(crate) fn click_scene(&mut self, cmd: &str) -> Result<bool> {
        match cmd {
            "Minus" => self.scene_view.zoom = choices::zoom(self.scene_view.zoom * 0.8),
            "Plus" => self.scene_view.zoom = choices::zoom(self.scene_view.zoom * 1.25),
            "TurnLeft" | "TurnRight" => {
                let quarter = std::f64::consts::FRAC_PI_2;
                let sign = if cmd == "TurnLeft" { 1. } else { -1. };
                self.scene_view.angle += sign * quarter;
                self.scene_view.pan = (0., 0.);
            }
            "MapWindow" | "LidarScope" => self.open_map_window(cmd == "LidarScope")?,
            "CollapseMap" => self.scene_view.map_collapsed ^= true,
            "Options" | "CloseOptions" => {
                let open =
                    get::<naui_winui3::Microsoft::UI::Xaml::UIElement>(&self.root, "Extras")?
                        .Visibility()?
                        == naui_winui3::Microsoft::UI::Xaml::Visibility::Visible;
                self.show("Extras", !open)?;
            }
            "CompareOpen" | "CompareClose" => {
                self.show("Compare", cmd == "CompareOpen")?;
                self.show("CompareOpen", cmd != "CompareOpen")?;
            }
            "FitScene" => {
                self.scene_view.reset();
                self.stop_following()?;
            }
            _ => return Ok(false),
        }
        Ok(true)
    }
}
