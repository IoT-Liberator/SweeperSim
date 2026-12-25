// SPDX-License-Identifier: Apache-2.0
//! The MCU Focus page: the processor, the buses and the wiring.

use crate::scene_canvas;
use crate::{get, Screen};
use naui_core::Painter;
use naui_winui3::Microsoft::UI::Xaml::Controls::ListView;
use sweepersim_gui_shared::diagrams;
use windows_core::Result;

impl Screen {
    pub(crate) fn wiring(&self, p: &mut Painter) {
        let (w, h) = (p.width(), p.height());
        diagrams::wiring(
            &mut scene_canvas::Fluent(p, self.dark()),
            &self.sim,
            w,
            h,
            self.bus,
        )
    }
}
impl Screen {
    /// The processor\x27s registers, the latest transfers and the counts.
    pub(crate) fn show_processor(&mut self) -> Result<()> {
        self.bus = get::<ListView>(&self.root, "Bus")?.SelectedIndex()?.max(0) as usize + 1;
        let (title, beside) = self.sim.diagram_heading();
        self.block("DiagramName", &title)?;
        self.block("DiagramBeside", &beside)?;
        self.block(
            "CpuTitle",
            &format!("{}  ·  {}", self.sim.mode_name(), self.sim.phase()),
        )?;
        self.block(
            "Registers",
            &self
                .sim
                .processor()
                .iter()
                .map(|(k, v)| format!("{k:<13}{v:>18}"))
                .collect::<Vec<_>>()
                .join("\n\n"),
        )?;
        self.block("Recent", &self.sim.transfers(self.bus))?;
        for i in 1..13 {
            self.block(&format!("Count{i}"), &self.sim.counts()[i].to_string())?
        }
        Ok(())
    }
}
