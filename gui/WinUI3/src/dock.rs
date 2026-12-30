// SPDX-License-Identifier: Apache-2.0
//! The bottom dock: the two consoles and the logic analyzer.

use crate::scene_canvas;
use crate::tool_windows::Tool;
use crate::{get, Screen};
use naui_core::Painter;
use naui_winui3::Microsoft::UI::Xaml::Controls::ComboBox;
use naui_winui3::Microsoft::UI::Xaml::Controls::Grid;
use naui_winui3::Microsoft::UI::Xaml::Controls::ScrollViewer;
use naui_winui3::Microsoft::UI::Xaml::Controls::Slider;
use naui_winui3::Microsoft::UI::Xaml::Controls::TextBlock;
use naui_winui3::Microsoft::UI::Xaml::Controls::TextBox;
use sweepersim_gui_shared::{choices, consoles, drawing, Session};
use windows::Foundation::IReference;
use windows::Foundation::PropertyValue;
use windows_core::Interface;
use windows_core::Result;
use windows_core::HSTRING;

/// The place of an analyzer's cursor. Its slider is coarser than a tick, so
/// the tick is kept until the reader moves the slider.
pub(crate) struct AnalyzerCursor {
    pub(crate) tick: u64,
    at: f64,
}

impl Default for AnalyzerCursor {
    fn default() -> Self {
        Self {
            tick: u64::MAX,
            at: 1000.,
        }
    }
}

impl AnalyzerCursor {
    /// Take up what the slider `Review` under `root` was moved to.
    pub(crate) fn follow(&mut self, root: &Grid, sim: &Session) -> Result<u64> {
        let at = get::<Slider>(root, "Review")?.Value()?;
        if at != self.at {
            self.at = at;
            self.tick = sim.review_tick(at / 1000.);
        }
        Ok(self.tick)
    }
    /// One window earlier or later.
    pub(crate) fn step(
        &mut self,
        root: &Grid,
        sim: &Session,
        span: f64,
        later: bool,
    ) -> Result<()> {
        self.tick = sim.step_review(self.follow(root, sim)?, span, later);
        let slider = get::<Slider>(root, "Review")?;
        slider.SetValue2(sim.review_position(self.tick) * 1000.)?;
        self.at = slider.Value()?;
        Ok(())
    }
    /// The newest again.
    pub(crate) fn live(&mut self, root: &Grid) -> Result<()> {
        let slider = get::<Slider>(root, "Review")?;
        slider.SetValue2(1000.)?;
        self.tick = u64::MAX;
        self.at = slider.Value()?;
        Ok(())
    }
}

/// Where a console was when it last followed its newest line, and the end it
/// was sent to.
#[derive(Clone, Copy)]
pub(crate) struct Followed {
    from: f64,
    to: f64,
}

impl Followed {
    /// The reader has scrolled away: only the end itself is followed again.
    const NOT: Self = Self {
        from: f64::INFINITY,
        to: f64::INFINITY,
    };
    pub(crate) const START: Self = Self { from: 0., to: 0. };
    /// Whether the reader has scrolled away from the end.
    pub(crate) fn is_away(self) -> bool {
        self.from.is_infinite()
    }
    /// Less than any step of a wheel, and more than what rounding takes.
    const NEAR: f64 = 2.;

    /// Whether a console at `offset`, which now ends at `end`, still follows.
    fn goes_on(self, offset: f64, end: f64) -> bool {
        // A larger window brings the end nearer.
        let there = offset >= self.to.min(end) - Self::NEAR;
        let on_its_way = (offset - self.from).abs() < Self::NEAR;
        there || on_its_way
    }
}

impl Screen {
    /// A console follows its newest line until the reader scrolls away from it,
    /// and follows again once scrolled back to the end. The lines being read stay
    /// where they are.
    pub(crate) fn console(&mut self, index: usize, key: &str, value: String) -> Result<()> {
        let view = get::<ScrollViewer>(&self.root, &format!("{key}Scroll"))?;
        let (offset, end) = (view.VerticalOffset()?, view.ScrollableHeight()?);
        let follow = self.followed[index].goes_on(offset, end);
        let target = get::<TextBlock>(&self.root, key)?;
        let old = target.Text()?;
        let new = HSTRING::from(&value);
        // How far the lines being read move up, as others go at the text's start.
        let mut up = 0.;
        if old != new {
            if !follow {
                let old = old.to_string();
                let gone = consoles::moved_on(&old, &value).map_or(0, |(gone, _)| gone);
                up = gone as f64 * target.ActualHeight()? / old.split('\n').count() as f64;
            }
            target.SetText(&new)?;
            view.UpdateLayout()?;
        }
        let scroll = |to: f64| {
            view.ChangeViewWithOptionalAnimation(
                None::<&IReference<f64>>,
                &PropertyValue::CreateDouble(to)?.cast::<IReference<f64>>()?,
                None::<&IReference<f32>>,
                true,
            )
        };
        self.followed[index] = if follow {
            let end = view.ScrollableHeight()?;
            if offset < end - 0.5 {
                scroll(end)?;
            }
            Followed {
                from: offset,
                to: end,
            }
        } else {
            if up > 0. {
                scroll((offset - up).max(0.))?;
            }
            Followed::NOT
        };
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
        } else if self.view == crate::panels::FOCUS {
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
        let shown = [true, parts.mcu_console, parts.logic_analyzer];
        // A chosen page that the run does not have gives way to the first one.
        let mut page = self.pick("DockPage")?;
        if shown.get(page) == Some(&false) {
            get::<ComboBox>(&self.root, "DockPage")?.SetSelectedIndex(0)?;
            page = 0;
        }
        self.show("DockPage", tabs && !self.beside_column())?;
        self.show("Dock", !self.beside_column() && (!tabs || page != 3))?;
        element("Dock")?.SetHeight(if short { 154. } else { 282. })?;
        for (i, key) in ["LinuxPanel", "McuPanel", "AnalyzerPanel"]
            .iter()
            .enumerate()
        {
            let item = element(key)?;
            Grid::SetColumn(&item, if tabs { 0 } else { i as i32 })?;
            // A panel takes the columns of those the run lacks after it.
            let span = match i {
                0 if !shown[1] && !shown[2] => 3,
                1 if !shown[2] => 2,
                _ => 1,
            };
            Grid::SetColumnSpan(&item, if tabs { 3 } else { span })?;
            self.show(key, shown[i] && (!tabs || i == page))?;
        }
        Ok(())
    }
    pub(crate) fn draw_analyzer(&self, p: &mut Painter) {
        let chosen = self.pick("Channel").ok().and_then(|i| i.checked_sub(1));
        self.draw_lanes(p, &self.lanes, self.analyzer_range, chosen)
    }
    pub(crate) fn draw_lanes(
        &self,
        p: &mut Painter,
        lanes: &[sweepersim_gui_shared::timeline::Lane],
        (end, span): (f64, f64),
        chosen: Option<usize>,
    ) {
        let (w, h) = (p.width(), p.height());
        drawing::logic(
            &mut scene_canvas::Fluent(p, self.dark(), self.contrast()),
            lanes,
            w,
            h,
            end,
            span,
            chosen,
        )
    }
}
impl Screen {
    /// The consoles and the analyzer.
    pub(crate) fn show_dock(&mut self) -> Result<()> {
        for (index, key, linux) in [(0, "Linux", true), (1, "Mcu", false)] {
            self.block(&format!("{key}Title"), &self.sim.console_title(linux))?;
            self.block(&format!("{key}Count"), &self.sim.console_count(linux))?;
            self.console(index, key, self.sim.console(linux))?;
            self.show(&format!("{key}Follow"), self.followed[index].is_away())?;
        }
        self.show("LogFile", self.sim.log_file().is_some())?;
        let review = self.analyzer_cursor.follow(&self.root, &self.sim)?;
        self.block("CursorTime", &self.sim.cursor_time(review))?;
        let (mcu, linux) = self.domains()?;
        let bytes = self.checked("BytesTab")?;
        self.show("Table", bytes)?;
        self.show("Signals", !bytes)?;
        if bytes {
            let channel = self.pick("Channel")?.checked_sub(1);
            let table = self.sim.bytes(review, channel, mcu, linux);
            self.block("Columns", &table.header)?;
            self.block("Shown", &format!("{} / {}", table.shown, table.total))?;
            self.text("Bytes", table.rows)?;
        } else {
            let span = choices::span(self.pick("Span")?);
            self.analyzer_range = (self.sim.timeline_end(review), span);
            self.lanes = self.sim.lanes(review, span, mcu, linux);
        }
        Ok(())
    }

    /// Show the run's events file in the file manager.
    pub(crate) fn show_log_file(&self) {
        use std::os::windows::process::CommandExt;
        let Some(path) = self.sim.log_file() else {
            return;
        };
        // It is not waited for.
        // Explorer wants the path alone in quotes, not the whole argument.
        let mut select = std::ffi::OsString::from("/select,\"");
        select.push(path);
        select.push("\"");
        let _ = std::process::Command::new("explorer")
            .raw_arg(select)
            .spawn();
    }
}

impl Screen {
    /// The buttons of the consoles and the analyzer; false for any other command.
    pub(crate) fn click_dock(&mut self, cmd: &str) -> Result<bool> {
        match cmd {
            "Send" => {
                let input = get::<TextBox>(&self.root, "Input")?;
                if self.sim.takes_input() {
                    self.sim.uart(&input.Text()?.to_string());
                    input.SetText(&HSTRING::new())?;
                }
            }
            "Live" => self.analyzer_cursor.live(&self.root)?,
            "Previous" | "Next" => {
                let span = choices::span(self.pick("Span")?);
                self.analyzer_cursor
                    .step(&self.root, &self.sim, span, cmd == "Next")?;
            }
            "LinuxFollow" => self.followed[0] = Followed::START,
            "McuFollow" => self.followed[1] = Followed::START,
            "LogFile" => self.show_log_file(),
            // Its accelerator is there for a robot without an analyzer too.
            "AnalyzerWindow" if self.sim.parts.logic_analyzer => {
                self.open_tool_window(Tool::Analyzer)?
            }
            "AnalyzerWindow" => {}
            _ => return Ok(false),
        }
        Ok(true)
    }
}
