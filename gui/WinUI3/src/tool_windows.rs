// SPDX-License-Identifier: Apache-2.0
//! The inspector's and the analyzer's own windows. They observe the main
//! window's session, which only the main window polls.
use super::*;
use crate::input::{connect_picker, connect_slider};
use crate::window::refresh_now;
use naui_winui3::Microsoft::UI::Xaml::Controls::Control;
use naui_winui3::Microsoft::UI::Xaml::ElementTheme;
/// Which of them a window is.
#[derive(Clone, Copy, PartialEq)]
pub enum Tool {
    Inspector,
    Analyzer,
}
pub struct ToolWindow {
    win: Window,
    root: Grid,
    plot: Option<Canvas>,
    analyzer_cursor: dock::AnalyzerCursor,
}
impl ToolWindow {
    /// Open and not minimised.
    pub(crate) fn shown(&self) -> bool {
        self.win.is_visible() && self.win.state() != naui_core::WindowState::Minimized
    }

    fn open(ui: &Ui, tool: Tool) -> Result<Self> {
        let analyzer = tool == Tool::Analyzer;
        let (title, w, h, markup) = if analyzer {
            (
                s::status_window(&s::analyzer_window_title()),
                820.,
                534.,
                include_str!("analyzer.xaml"),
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
        let plot = if analyzer {
            let plot = ui.canvas().map_err(fail)?;
            get::<Grid>(&root, "Plot")?
                .Children()?
                .Append(&plot.native_grid())?;
            plot.on_draw(|p| {
                let _ = access(|s| {
                    if let Some(window) = s.analyzer.as_ref() {
                        let (mcu, linux) = window.domains()?;
                        let tick = window.analyzer_cursor.tick();
                        let span =
                            sweepersim_gui_shared::choices::span(selected(&window.root, "Span")?);
                        let lanes = s.sim.lanes(tick, span, mcu, linux);
                        let chosen = selected(&window.root, "Channel")?.checked_sub(1);
                        s.draw_lanes(p, &lanes, (s.sim.timeline_end(tick), span), chosen);
                    }
                    Ok(())
                });
            });
            for name in ["Now", "Previous", "Next"] {
                get::<Button>(&root, name)?.Click(&RoutedEventHandler::new(move |_, _| {
                    access(|s| s.move_analyzer_cursor(name))?;
                    refresh_now()
                }))?;
            }
            Some(plot)
        } else {
            None
        };
        let (pickers, slider): (&[&str], _) = if analyzer {
            (&["Channels", "Span", "Channel"], "Review")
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
        Ok(Self {
            win,
            root,
            plot,
            analyzer_cursor: Default::default(),
        })
    }
    pub(crate) fn set_theme(&self, theme: ElementTheme) -> Result<()> {
        self.root.SetRequestedTheme(theme)
    }
    /// Which processors' channels the filter asks for.
    fn domains(&self) -> Result<(bool, bool)> {
        let filter = selected(&self.root, "Channels")?;
        Ok((filter != 2, filter != 1))
    }
    pub fn choose_inspector(&self, page: usize) -> Result<()> {
        get::<ComboBox>(&self.root, "Inspector")?.SetSelectedIndex(page as i32)
    }
    /// The analyzer's window back at the newest.
    pub(crate) fn live(&mut self) -> Result<()> {
        self.analyzer_cursor.live(&self.root)
    }
    /// The inspector's window back at the newest.
    pub(crate) fn seek_newest(&self) -> Result<()> {
        get::<Slider>(&self.root, "Seek")?.SetValue2(1000.)
    }
    pub fn close(self) {
        if self.win.is_visible() {
            self.win.close();
        }
    }
}
impl Screen {
    pub fn open_tool_window(&mut self, tool: Tool) -> Result<()> {
        let slot = if tool == Tool::Analyzer {
            &mut self.analyzer
        } else {
            &mut self.inspector
        };
        if let Some(w) = slot.as_ref().filter(|w| w.win.is_visible()) {
            w.win.show();
            return Ok(());
        }
        let opened = ToolWindow::open(&self.ui, tool)?;
        opened.set_theme(crate::remembered::theme(self.kept.appearance))?;
        *slot = Some(opened);
        self.refresh_tool_windows()
    }
    pub fn refresh_tool_windows(&mut self) -> Result<()> {
        if self.inspector.as_ref().is_some_and(|p| !p.win.is_visible()) {
            self.inspector = None;
        }
        if self.analyzer.as_ref().is_some_and(|p| !p.win.is_visible()) {
            self.analyzer = None;
        }
        if let Some(panel) = &self.inspector {
            let mode = selected(&panel.root, "Inspector")? as u32;
            if mode == sweepersim_gui_shared::choices::inspector_page("power") {
                self.sim.electrical();
            }
            let slider = get::<Slider>(&panel.root, "Seek")?;
            let chassis = sweepersim_gui_shared::choices::inspector_page("chassis");
            slider.cast::<Control>()?.SetIsEnabled(mode == chassis)?;
            let tick = self.sim.history_tick(slider.Value()? / 1000.);
            set_text(&panel.root, "Details", &self.sim.report(mode, tick))?;
        }
        if let Some(panel) = &mut self.analyzer {
            let tick = panel.analyzer_cursor.follow(&panel.root, &self.sim)?;
            let (mcu, linux) = panel.domains()?;
            let channel = selected(&panel.root, "Channel")?.checked_sub(1);
            let table = self.sim.bytes(tick, channel, mcu, linux);
            set_text(&panel.root, "Columns", &table.header)?;
            set_text(
                &panel.root,
                "Shown",
                &format!("{} / {}", table.shown, table.total),
            )?;
            set_text(&panel.root, "Details", &table.rows)?;
            set_text(&panel.root, "CursorTime", &self.sim.cursor_time(tick))?;
        }
        Ok(())
    }
    /// A button of the analyzer's window that moves its cursor.
    fn move_analyzer_cursor(&mut self, button: &str) -> Result<()> {
        let Some(panel) = &mut self.analyzer else {
            return Ok(());
        };
        if button == "Now" {
            return panel.analyzer_cursor.live(&panel.root);
        }
        let span = sweepersim_gui_shared::choices::span(selected(&panel.root, "Span")?);
        panel
            .analyzer_cursor
            .step(&panel.root, &self.sim, span, button == "Next")
    }
    pub fn analyzer_window_plot(&self) -> Option<Canvas> {
        self.analyzer
            .as_ref()
            .filter(|w| w.shown())
            .and_then(|w| w.plot.clone())
    }
    pub fn close_tool_windows(&mut self) {
        if let Some(p) = self.inspector.take() {
            p.close()
        }
        if let Some(p) = self.analyzer.take() {
            p.close()
        }
    }
}
