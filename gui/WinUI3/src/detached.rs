// SPDX-License-Identifier: Apache-2.0
//! Additional native windows observe the same session. Only the main window polls it.
use super::*;
use crate::input::{connect_picker, connect_slider};
use naui_winui3::Microsoft::UI::Xaml::Controls::Control;
pub struct Detached {
    win: Window,
    root: Grid,
    plot: Option<Canvas>,
}
impl Detached {
    fn open(ui: &Ui, scope: bool) -> Result<Self> {
        let (title, w, h, markup) = if scope {
            (
                s::status_window(&s::analyzer_window_title()),
                820.,
                534.,
                include_str!("scope.xaml"),
            )
        } else {
            (
                s::status_window(&s::inspector_title()),
                440.,
                640.,
                include_str!("inspector.xaml"),
            )
        };
        let root: Grid = XamlReader::Load(&HSTRING::from(filled(s::xaml(markup))))?.cast()?;
        let win = ui.window(&title, w, h).map_err(fail)?;
        let plot = if scope {
            let plot = ui.canvas().map_err(fail)?;
            get::<Grid>(&root, "Plot")?
                .Children()?
                .Append(&plot.native_grid())?;
            plot.on_draw(|p| {
                let _ = access(|s| {
                    if let Some(window) = s.analyzer.as_ref() {
                        let (tick, mcu, linux) = window.position(s)?;
                        let span = sweepersim_gui_shared::choices::span(window.selected("Span")?);
                        let lanes = s.sim.lanes(tick, span, mcu, linux);
                        s.draw_lanes(p, &lanes, (s.sim.timeline_end(tick), span));
                    }
                    Ok(())
                });
            });
            get::<Button>(&root, "Now")?.Click(&RoutedEventHandler::new(|_, _| {
                access(|s| {
                    if let Some(panel) = s.analyzer.as_ref() {
                        get::<Slider>(&panel.root, "Review")?.SetValue2(1000.)?;
                    }
                    Ok(())
                })
            }))?;
            Some(plot)
        } else {
            None
        };
        let (pickers, slider): (&[&str], _) = if scope {
            (&["Channels", "Span"], "Review")
        } else {
            (&["Inspector"], "Seek")
        };
        for name in pickers {
            connect_picker(&root, name)?;
        }
        connect_slider(&root, slider)?;
        win.native_window().SetContent(&root)?;
        set_icon(&win)?;
        win.show();
        Ok(Self { win, root, plot })
    }
    fn selected(&self, id: &str) -> Result<usize> {
        Ok(get::<ComboBox>(&self.root, id)?.SelectedIndex()?.max(0) as usize)
    }
    fn position(&self, s: &Screen) -> Result<(u64, bool, bool)> {
        let filter = self.selected("Channels")?;
        let time = get::<Slider>(&self.root, "Review")?.Value()? / 1000.;
        Ok((s.sim.review_tick(time), filter != 2, filter != 1))
    }
    pub fn choose_inspector(&self, page: usize) -> Result<()> {
        get::<ComboBox>(&self.root, "Inspector")?.SetSelectedIndex(page as i32)
    }
    fn set_text(&self, value: String) -> Result<()> {
        let view = get::<TextBlock>(&self.root, "Details")?;
        let text = HSTRING::from(value);
        if view.Text()? != text {
            view.SetText(&text)?;
        }
        Ok(())
    }
    pub fn close(self) {
        if self.win.is_visible() {
            self.win.close();
        }
    }
}
impl Screen {
    pub fn open_panel(&mut self, scope: bool) -> Result<()> {
        let slot = if scope {
            &mut self.analyzer
        } else {
            &mut self.inspector
        };
        if let Some(w) = slot.as_ref().filter(|w| w.win.is_visible()) {
            w.win.show();
            return Ok(());
        }
        let opened = Detached::open(&self.ui, scope)?;
        opened
            .root
            .SetRequestedTheme(crate::remembered::theme(self.kept.appearance))?;
        *slot = Some(opened);
        self.refresh_panels()
    }
    pub fn refresh_panels(&mut self) -> Result<()> {
        if self.inspector.as_ref().is_some_and(|p| !p.win.is_visible()) {
            self.inspector = None;
        }
        if self.analyzer.as_ref().is_some_and(|p| !p.win.is_visible()) {
            self.analyzer = None;
        }
        if let Some(panel) = &self.inspector {
            let mode = panel.selected("Inspector")? as u32;
            if mode == 5 {
                if let Err(e) = self.sim.electrical() {
                    self.problem = e;
                }
            }
            let slider = get::<Slider>(&panel.root, "Seek")?;
            slider.cast::<Control>()?.SetIsEnabled(mode == 0)?;
            let tick = self.sim.history_tick(slider.Value()? / 1000.);
            panel.set_text(self.sim.report(mode, tick))?;
        }
        if let Some(panel) = &self.analyzer {
            let (tick, mcu, linux) = panel.position(self)?;
            panel.set_text(self.sim.byte_rows(tick, mcu, linux))?;
        }
        Ok(())
    }
    pub fn detached_plot(&self) -> Option<Canvas> {
        self.analyzer
            .as_ref()
            .filter(|w| w.win.is_visible())
            .and_then(|w| w.plot.clone())
    }
    pub fn close_panels(&mut self) {
        if let Some(p) = self.inspector.take() {
            p.close()
        }
        if let Some(p) = self.analyzer.take() {
            p.close()
        }
    }
}
