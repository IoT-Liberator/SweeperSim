// SPDX-License-Identifier: Apache-2.0
//! The MCU Focus page: the processor, the buses and the wiring.

use crate::scene_canvas;
use crate::{get, Screen};
use naui_core::Painter;
use naui_winui3::Microsoft::UI::Xaml::Controls::ListView;
use sweepersim_gui_shared::channels::Row;
use sweepersim_gui_shared::drawing;
use sweepersim_gui_shared::strings as s;
use windows_core::Result;

impl Screen {
    pub(crate) fn wiring(&self, p: &mut Painter) {
        let (w, h) = (p.width(), p.height());
        drawing::wiring(
            &mut scene_canvas::Fluent(p, self.dark()),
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
