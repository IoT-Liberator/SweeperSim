// SPDX-License-Identifier: Apache-2.0
//! The bottom dock: the two consoles and the logic analyzer.

use crate::scene_canvas;
use crate::{get, Screen};
use naui_core::Painter;
use naui_winui3::Microsoft::UI::Xaml::Controls::ComboBox;
use naui_winui3::Microsoft::UI::Xaml::Controls::Grid;
use naui_winui3::Microsoft::UI::Xaml::Controls::ScrollViewer;
use naui_winui3::Microsoft::UI::Xaml::Controls::Slider;
use naui_winui3::Microsoft::UI::Xaml::Controls::TextBlock;
use naui_winui3::Microsoft::UI::Xaml::Controls::TextBox;
use sweepersim_gui_shared::drawing;
use windows::Foundation::IReference;
use windows::Foundation::PropertyValue;
use windows_core::Interface;
use windows_core::Result;
use windows_core::HSTRING;
impl Screen {
    /// A console follows its newest line until the reader scrolls away from it,
    /// and follows again once scrolled back to the end.
    pub(crate) fn console(&mut self, index: usize, key: &str, value: String) -> Result<()> {
        let view = get::<ScrollViewer>(&self.root, &format!("{key}Scroll"))?;
        let (offset, end) = (view.VerticalOffset()?, view.ScrollableHeight()?);
        // A larger window brings the end nearer.
        let follow = offset >= self.console_end[index].min(end) - 24.;
        let target = get::<TextBlock>(&self.root, key)?;
        let value = HSTRING::from(value);
        let changed = target.Text()? != value;
        if changed {
            target.SetText(&value)?;
            view.UpdateLayout()?;
        }
        if follow {
            let end = view.ScrollableHeight()?;
            if offset < end - 0.5 {
                view.ChangeViewWithOptionalAnimation(
                    None::<&IReference<f64>>,
                    &PropertyValue::CreateDouble(end)?.cast::<IReference<f64>>()?,
                    None::<&IReference<f32>>,
                    true,
                )?;
            }
            self.console_end[index] = end;
        } else {
            self.console_end[index] = end.max(self.console_end[index]);
        }
        Ok(())
    }
    pub(crate) fn text(&self, key: &str, value: String) -> Result<()> {
        let b = get::<TextBox>(&self.root, key)?;
        let value = HSTRING::from(value);
        if b.Text()? != value {
            b.SetText(&value)?;
            b.SetSelectionStart(value.len() as i32)?;
        }
        Ok(())
    }
    pub(crate) fn arrange(&self, compact: bool, short: bool) -> Result<()> {
        use naui_winui3::Microsoft::UI::Xaml::FrameworkElement;
        let element = |key| get::<FrameworkElement>(&self.root, key);
        let side = element("Sidebar")?;
        Grid::SetRow(&side, i32::from(compact))?;
        Grid::SetColumn(&side, if compact { 1 } else { 2 })?;
        side.SetWidth(if compact {
            f64::NAN
        } else if self.view == 1 {
            334.
        } else {
            440.
        })?;
        side.SetMaxHeight(if compact {
            if short {
                105.
            } else {
                180.
            }
        } else {
            f64::INFINITY
        })?;
        let tabs = compact || short;
        let parts = self.sim.parts;
        let shown = [true, parts.motor_controller, parts.motor_controller];
        // A chosen page that the run does not have gives way to the first one.
        let mut page = self.pick("DockPage")?;
        if shown.get(page) == Some(&false) {
            get::<ComboBox>(&self.root, "DockPage")?.SetSelectedIndex(0)?;
            page = 0;
        }
        self.show("DockPage", tabs && self.view != 2)?;
        self.show("Dock", self.view != 2 && (!tabs || page != 3))?;
        element("Dock")?.SetHeight(if short { 154. } else { 282. })?;
        for (i, key) in ["LinuxPanel", "McuPanel", "AnalyzerPanel"]
            .iter()
            .enumerate()
        {
            let item = element(key)?;
            Grid::SetColumn(&item, if tabs { 0 } else { i as i32 })?;
            Grid::SetColumnSpan(&item, if tabs { 3 } else { 1 })?;
            self.show(key, shown[i] && (!tabs || i == page))?;
        }
        Ok(())
    }
    pub(crate) fn scope(&self, p: &mut Painter) {
        self.draw_lanes(p, &self.lanes, self.scale)
    }
    pub(crate) fn draw_lanes(
        &self,
        p: &mut Painter,
        lanes: &[sweepersim_gui_shared::timeline::Lane],
        (end, span): (f64, f64),
    ) {
        let (w, h) = (p.width(), p.height());
        drawing::logic(
            &mut scene_canvas::Fluent(p, self.dark()),
            lanes,
            w,
            h,
            end,
            span,
        )
    }
}
impl Screen {
    /// The consoles and the analyzer.
    pub(crate) fn show_dock(&mut self) -> Result<()> {
        self.block("LinuxCount", &self.sim.console_count(true))?;
        self.block("StmCount", &self.sim.console_count(false))?;
        self.console(0, "Linux", self.sim.console(true))?;
        self.console(1, "Stm", self.sim.console(false))?;
        let review = self
            .sim
            .review_tick(get::<Slider>(&self.root, "Review")?.Value()? / 1000.);
        self.block("CursorTime", &self.sim.cursor_time(review))?;
        let (mcu, linux) = self.domains()?;
        let bytes = self.checked("BytesTab")?;
        self.show("Bytes", bytes)?;
        self.show("Signals", !bytes)?;
        if bytes {
            self.text("Bytes", self.sim.byte_rows(review, mcu, linux))?;
        } else {
            let span = sweepersim_gui_shared::choices::span(self.pick("Span")?);
            self.scale = (self.sim.timeline_end(review), span);
            self.lanes = self.sim.lanes(review, span, mcu, linux);
        }
        Ok(())
    }
}
