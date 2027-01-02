// SPDX-License-Identifier: Apache-2.0
//! The MCU Focus page: the processor, the buses and the wiring.

use crate::scene_canvas;
use crate::{get, Screen};
use naui_core::Painter;
use naui_winui3::Microsoft::UI::Xaml::Controls::ListView;
use naui_winui3::Microsoft::UI::Xaml::Controls::{NumberBox, Slider};
use naui_winui3::Microsoft::UI::Xaml::{Automation::AutomationProperties, UIElement};
use sweepersim_gui_shared::channels::Row;
use sweepersim_gui_shared::drawing;
use sweepersim_gui_shared::strings as s;
use windows_core::{Result, HSTRING};

impl Screen {
    pub(crate) fn wiring(&self, p: &mut Painter) {
        let (w, h) = (p.width(), p.height());
        drawing::wiring(
            &mut scene_canvas::Fluent(p, self.dark(), self.contrast()),
            &self.sim,
            w,
            h,
            Row::at(self.bus),
        )
    }
}
impl Screen {
    /// The CPU card, the chosen peripheral and the counts.
    pub(crate) fn show_processor(&mut self) -> Result<()> {
        let list = get::<ListView>(&self.root, "Bus")?;
        match usize::try_from(list.SelectedIndex()?) {
            Ok(row) => self.bus = row,
            Err(_) => list.SetSelectedIndex(self.bus as i32)?,
        }
        let row = Row::at(self.bus);
        let (title, beside) = self.sim.diagram_heading();
        self.block("DiagramName", &title)?;
        self.block("DiagramBeside", &beside)?;
        self.block("CpuTitle", &self.sim.processor_title())?;
        let lines = |rows: Vec<(String, String)>| {
            rows.iter()
                .map(|(k, v)| format!("{k:<13}{v:>18}"))
                .collect::<Vec<_>>()
                .join("\n")
        };
        let registers = match self.sim.cpu_registers() {
            Some(rows) => lines(rows),
            None => s::mcu_no_registers(),
        };
        self.block(
            "Registers",
            &format!(
                "{}\n\n{}\n{registers}",
                lines(self.sim.processor()),
                s::mcu_registers()
            ),
        )?;
        self.block(
            "DetailTitle",
            &row.name(&self.sim.board).unwrap_or_default(),
        )?;
        // A row the robot has no such thing for takes no room.
        for (i, name) in self.sim.row_names().iter().enumerate() {
            self.show(&format!("Row{i}"), name.is_some())?;
            let item = get::<UIElement>(&self.root, &format!("Row{i}"))?;
            let said = name.as_deref().unwrap_or_default();
            AutomationProperties::SetName(&item, &HSTRING::from(said))?;
            self.block(&format!("Name{i}"), name.as_deref().unwrap_or_default())?;
        }
        self.block("Detail", &lines(self.sim.peripheral_detail(row)))?;
        self.block("Recent", &self.sim.latest_transfers(row))?;
        for (i, count) in self.sim.peripheral_counts().iter().enumerate() {
            self.block(&format!("Count{i}"), count)?
        }
        Ok(())
    }
}

impl Screen {
    /// The buttons of the MCU bench; false for any other command.
    pub(crate) fn click_bench(&mut self, cmd: &str) -> Result<bool> {
        match cmd {
            "Drive" | "Brake" => {
                let v = get::<Slider>(&self.root, "Velocity")?;
                let w = get::<Slider>(&self.root, "Turn")?;
                self.show("Placement", false)?;
                if cmd == "Brake" {
                    v.SetValue2(0.)?;
                    w.SetValue2(0.)?;
                }
                self.sim.drive(v.Value()?, w.Value()?, cmd == "Brake");
            }
            "Pose" => {
                self.sim.pause_for_pose();
                let (w, h) = self.sim.scene.extent();
                let r = self.sim.live;
                for (id, max, value) in [
                    ("PosX", w, r.pose[0]),
                    ("PosY", h, r.pose[1]),
                    ("Heading", 360., r.pose[2].to_degrees()),
                ] {
                    let field = get::<NumberBox>(&self.root, id)?;
                    field.SetMaximum(max)?;
                    field.SetValue2(value)?;
                }
                self.show("Placement", true)?;
            }
            "Place" => {
                let read = |key| get::<NumberBox>(&self.root, key)?.Value();
                let (x, y, angle) = (read("PosX")?, read("PosY")?, read("Heading")?);
                if [x, y, angle].iter().all(|n| n.is_finite()) {
                    self.sim.pause_for_pose();
                    self.sim.place(x, y, angle.to_radians());
                    self.show("Placement", false)?;
                    self.host.problem.clear();
                } else {
                    self.host.problem = s::error_place_missing();
                }
            }
            "DismissPose" => {
                self.show("Placement", false)?;
                self.host.problem.clear();
            }
            "UntilReply" | "UntilImu" => self.sim.until_next(cmd == "UntilReply"),
            _ => return Ok(false),
        }
        Ok(true)
    }
}
