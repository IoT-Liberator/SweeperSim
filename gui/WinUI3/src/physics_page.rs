// SPDX-License-Identifier: Apache-2.0
//! The Physics page: the run's physics graphs.

use crate::scene_canvas;
use crate::Screen;
use naui_core::Painter;
use sweepersim_gui_shared::drawing;
use sweepersim_gui_shared::HZ;

impl Screen {
    pub(crate) fn history_plots(&self, p: &mut Painter) {
        let (w, h) = (p.width(), p.height());
        let plots = self
            .sim
            .plots(self.history, 5 * HZ as u64, w.max(2.) as usize);
        drawing::history(&mut scene_canvas::Fluent(p, self.dark()), &plots, w, h)
    }
}
