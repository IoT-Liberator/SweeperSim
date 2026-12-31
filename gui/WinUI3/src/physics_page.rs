// SPDX-License-Identifier: Apache-2.0
//! The Physics page: the run's physics graphs.

use crate::{get, scene_canvas, Screen};
use naui_core::Painter;
use naui_winui3::Microsoft::UI::Xaml::Controls::{
    ComboBox, Grid, ScrollBarVisibility, ScrollMode, ScrollViewer,
};
use sweepersim_gui_shared::{drawing, physics};
use windows_core::Result;

impl Screen {
    pub(crate) fn physics_plots(&self, p: &mut Painter) {
        let (w, h) = (p.width(), p.height());
        let span = get::<ComboBox>(&self.root, "PlotSpan")
            .and_then(|spans| spans.SelectedIndex())
            .map_or(physics::default_span(), |i| i.max(0) as usize);
        let columns = drawing::physics_columns(w);
        let plot = self
            .sim
            .physics(self.physics_cursor.tick, physics::span_ticks(span), columns);
        drawing::physics(
            &mut scene_canvas::Fluent(p, self.dark(), self.contrast()),
            &plot,
            w,
            h,
        )
    }

    /// The lanes scroll where they would get too low; no other view does.
    pub(crate) fn scroll_lanes(&self, lanes: bool) -> Result<()> {
        let height = if lanes { drawing::physics_height() } else { 0. };
        get::<Grid>(&self.root, "Surface")?.SetMinHeight(height)?;
        let scroller = get::<ScrollViewer>(&self.root, "SurfaceScroll")?;
        scroller.SetVerticalScrollMode(if lanes {
            ScrollMode::Auto
        } else {
            ScrollMode::Disabled
        })?;
        scroller.SetVerticalScrollBarVisibility(if lanes {
            ScrollBarVisibility::Auto
        } else {
            ScrollBarVisibility::Disabled
        })
    }
}
