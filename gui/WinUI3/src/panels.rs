// SPDX-License-Identifier: Apache-2.0
use super::*;
use naui_winui3::Microsoft::UI::Xaml::{
    Automation::AutomationProperties,
    Controls::{AppBarButton, ListView, NavigationView, Primitives::ToggleButton, ScrollViewer},
};
use naui_winui3::Microsoft::UI::Xaml::{ElementTheme, UIElement, Visibility};
use sweepersim_gui_shared::diagrams;
use windows::Foundation::{IReference, PropertyValue};
pub const VIEWS: [&str; 3] = ["Sim", "Focus", "Mech"];
const BLUE: Color = Color::rgb(32, 134, 226);
const GOLD: Color = Color::rgb(223, 138, 39);
impl Screen {
    pub(crate) fn checked(&self, key: &str) -> Result<bool> {
        get::<ToggleButton>(&self.root, key)?.IsChecked()?.Value()
    }
    pub fn stop_following(&self) -> Result<()> {
        let off = PropertyValue::CreateBoolean(false)?.cast::<IReference<bool>>()?;
        get::<ToggleButton>(&self.root, "Follow")?.SetIsChecked(&off)
    }
    pub fn domains(&self) -> Result<(bool, bool)> {
        Ok((self.checked("McuDomain")?, self.checked("LinuxDomain")?))
    }
    pub fn block(&self, key: &str, text: &str) -> Result<()> {
        let target = get::<TextBlock>(&self.root, key)?;
        let v = HSTRING::from(text);
        if target.Text()? != v {
            target.SetText(&v)?
        }
        Ok(())
    }
    pub fn select_view(&self) -> Result<()> {
        let nav = get::<NavigationView>(&self.root, "Nav")?;
        nav.SetSelectedItem(&get::<IInspectable>(&self.root, VIEWS[self.view])?)
    }
    fn navigation(&mut self) -> Result<()> {
        let nav = get::<NavigationView>(&self.root, "Nav")?;
        if let Ok(sel) = nav.SelectedItem() {
            if nav.SettingsItem().is_ok_and(|settings| settings == sel) {
                self.select_view()?;
                self.settings_action("Settings")?;
            }
            for (i, key) in VIEWS.iter().enumerate() {
                if self.view != i && sel == get::<IInspectable>(&self.root, key)? {
                    self.view = i;
                    get::<ComboBox>(&self.root, "Inspector")?.SetSelectedIndex([1, 4, 0][i])?;
                    self.show("Extras", false)?;
                }
            }
        }
        Ok(())
    }
    pub fn pick(&self, name: &str) -> Result<usize> {
        Ok(get::<ComboBox>(&self.root, name)?.SelectedIndex()?.max(0) as usize)
    }
    pub fn show(&self, name: &str, show: bool) -> Result<()> {
        let v = get::<UIElement>(&self.root, name)?;
        let state = if show {
            Visibility::Visible
        } else {
            Visibility::Collapsed
        };
        if v.Visibility()? != state {
            v.SetVisibility(state)?;
        }
        Ok(())
    }
    /// A console follows its newest line until the reader scrolls away from it,
    /// and follows again once scrolled back to the end.
    fn console(&mut self, index: usize, key: &str, value: String) -> Result<()> {
        let view = get::<ScrollViewer>(&self.root, &format!("{key}Scroll"))?;
        let (offset, end) = (view.VerticalOffset()?, view.ScrollableHeight()?);
        let follow = offset >= self.console_end[index] - 24.;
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
    fn text(&self, key: &str, value: String) -> Result<()> {
        let b = get::<TextBox>(&self.root, key)?;
        let value = HSTRING::from(value);
        if b.Text()? != value {
            b.SetText(&value)?;
            b.SetSelectionStart(value.len() as i32)?;
        }
        Ok(())
    }
    pub fn arrange(&self, compact: bool, short: bool) -> Result<()> {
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
        let page = self.pick("DockPage")?;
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
            self.show(key, !tabs || i == page)?;
        }
        Ok(())
    }
    pub fn update_panels(&mut self) -> Result<()> {
        self.navigation()?;
        let detail = self.detail.native_grid();
        let twin = get::<Grid>(&self.root, "Twin")?.Children()?;
        let mini = get::<Grid>(&self.root, "Mini")?.Children()?;
        if self.view == 1 && mini.Size()? == 0 {
            twin.Clear()?;
            mini.Append(&detail)?
        }
        if self.view == 0 && twin.Size()? == 0 {
            mini.Clear()?;
            twin.Append(&detail)?
        }
        let (sim, focus, mech) = (self.view == 0, self.view == 1, self.view == 2);
        let width = self.root.ActualWidth()?;
        self.show("FloorBar", sim)?;
        self.show("SyncBadge", width >= 1100.)?;
        self.show("DiagramTitle", focus)?;
        self.show("StatsPanel", mech)?;
        if mech {
            let c = self.stage.camera;
            self.show(
                "BrushPreview",
                sweepersim_gui_shared::robot_model::Preview::active(c, &self.sim)
                    && c.subject != 2
                    && !self.chart,
            )?;
            self.preview.enabled = [self.checked("MainRoll")?, self.checked("SideRoll")?];
            self.preview.slow = self.checked("SlowRoll")?;
        }
        self.show("RobotPanel", sim)?;
        self.show("Telemetry", sim)?;
        self.show("Activity", focus)?;
        self.show("BenchStep", self.sim.config.bench())?;
        self.show("Overlays", self.scene_view.map != 1)?;
        self.place_compare(sim)?;
        if !sim {
            self.show("Extras", false)?
        }
        self.block("Zoom", &format!("{:.0}%", 100. * self.scene_view.zoom))?;
        self.block("Sync", &self.sim.sync_line())?;
        if sim {
            use naui_winui3::Microsoft::UI::Xaml::FrameworkElement;
            // The sensor drawing grows with the robot's labels.
            get::<FrameworkElement>(&self.root, "Twin")?.SetHeight(
                sweepersim_gui_shared::diagrams::twin_height(&self.sim.geometry).max(218.),
            )?;
            self.block(
                "RobotTitle",
                &format!(
                    "{}  ·  {}",
                    sweepersim_gui_shared::robot_model::title(
                        self.sim
                            .view
                            .motion
                            .model
                            .clamp(1, sweepersim_gui_shared::robot_model::MAX_ID)
                    ),
                    self.sim.phase()
                ),
            )?;
            AutomationProperties::SetName(
                &get::<Grid>(&self.root, "Twin")?,
                &HSTRING::from(self.sim.sensor_summary()),
            )?;
            for (i, (a, b)) in self.sim.tiles().iter().enumerate() {
                self.block(&format!("Value{i}"), a)?;
                self.block(&format!("Detail{i}"), b)?;
            }
        }
        if focus {
            self.bus = get::<ListView>(&self.root, "Bus")?.SelectedIndex()?.max(0) as usize + 1;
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
                self.block(&format!("Count{i}"), &self.sim.counts[i].to_string())?
            }
        }
        self.show("FocusBar", self.view == 1)?;
        self.show("MechanicsBar", self.view == 2)?;
        self.show("Seek", self.view == 2)?;
        self.arrange(
            self.root.ActualWidth()? < 1110.,
            self.root.ActualHeight()? < 735.,
        )?;
        self.fields()?;
        // Record the MCU's transfers only while something shows them: the
        // dock's analyzer (or its detached window) and the MCU Focus counts.
        let tabs = self.root.ActualWidth()? < 1110. || self.root.ActualHeight()? < 735.;
        let docked = self.view == 0 && (!tabs || self.pick("DockPage")? == 2);
        self.sim
            .set_tracing(docked || self.view == 1 || self.analyzer.is_some());

        self.chart = self.pick("ChartMode")? == 1;
        self.scene_view.map = self.pick("MapMode")? as u32;
        self.scene_view.iso = self.checked("Iso")?;
        self.scene_view.trail = self.checked("Trail")?;
        self.scene_view.rays = self.checked("LiDAR")?;
        self.scene_view.coverage = self.checked("Brushes")?;
        self.scene_view.contacts = self.checked("Contacts")?;
        self.scene_view.follow = self.checked("Follow")?;
        self.scene_view.segments = self.checked("Zones")?;
        self.scene_view.robot = self.checked("RobotLayer")?;
        self.sim.refresh_view(self.scene_view, u64::MAX);
        self.sim.set_speed(self.pick("Speed")?);
        let running = self.sim.running();
        let board = self.sim.config.board();
        let bench = self.sim.config.bench();
        self.show("Bench", bench && running)?;
        self.show("RobotKeys", !bench)?;
        let model = self
            .sim
            .view
            .motion
            .model
            .clamp(1, sweepersim_gui_shared::robot_model::MAX_ID);
        let name = sweepersim_gui_shared::robot_model::title(model);
        get::<TextBlock>(&self.root, "RobotName")?.SetText(&HSTRING::from(name))?;
        for (name, enabled) in [
            ("Step", !board && running),
            ("Send", board && running),
            ("UntilReply", bench && running),
            ("UntilImu", bench && running),
            ("Start", !bench && running),
            ("Home", !bench && running),
            ("Spot", !bench && running),
            ("Speed", !board),
        ] {
            get::<naui_winui3::Microsoft::UI::Xaml::Controls::Control>(&self.root, name)?
                .SetIsEnabled(enabled)?;
        }
        let title = if !running {
            s::cmd_run()
        } else if self.sim.paused {
            s::cmd_resume()
        } else {
            s::cmd_pause()
        };
        use naui_winui3::Microsoft::UI::Xaml::Controls::FontIcon;
        get::<FontIcon>(&self.root, "PlayIcon")?.SetGlyph(&HSTRING::from(
            if running && !self.sim.paused {
                "\u{e769}"
            } else {
                "\u{e768}"
            },
        ))?;
        get::<AppBarButton>(&self.root, "Play")?.SetLabel(&HSTRING::from(title))?;
        let inspector = self.pick("Inspector")? as u32;
        if inspector == 5 {
            if let Err(e) = self.sim.electrical() {
                self.problem = e;
            }
        }
        self.history = self
            .sim
            .history_tick(get::<Slider>(&self.root, "Seek")?.Value()? / 1000.);
        if mech {
            self.block("Stats", &self.sim.report(inspector, self.history))?;
        }
        if self.view != 2 {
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
                let span = sweepersim_gui_shared::readouts::SPANS[self.pick("Span")?];
                self.scale = (self.sim.timeline_end(review), span);
                self.lanes = self.sim.lanes(review, span, mcu, linux);
            }
        }
        Ok(())
    }
    /// The button that opens the comparison sits in the robot map's title bar.
    fn place_compare(&self, sim: bool) -> Result<()> {
        use naui_winui3::Microsoft::UI::Xaml::{FrameworkElement, Thickness};
        let surface = get::<Grid>(&self.root, "Surface")?;
        let open = self.comparing()?;
        let inset = diagrams::inset(&self.sim, surface.ActualWidth()?, surface.ActualHeight()?)
            .filter(|_| sim && self.scene_view.map == 0 && !open);
        if let Some((left, top, width, _)) = inset {
            get::<FrameworkElement>(&self.root, "CompareOpen")?.SetMargin(Thickness {
                Left: left + width - 84.,
                Top: top + 3.,
                Right: 0.,
                Bottom: 0.,
            })?;
        }
        self.show("CompareOpen", inset.is_some())?;
        if !sim {
            self.show("Compare", false)?;
        }
        Ok(())
    }
    pub fn comparing(&self) -> Result<bool> {
        Ok(get::<UIElement>(&self.root, "Compare")?.Visibility()? == Visibility::Visible)
    }
    pub fn ink(&self) -> Color {
        if self
            .root
            .ActualTheme()
            .is_ok_and(|t| t == ElementTheme::Dark)
        {
            Color::rgb(227, 230, 235)
        } else {
            Color::rgb(34, 40, 52)
        }
    }
    pub fn dark(&self) -> bool {
        self.root
            .ActualTheme()
            .is_ok_and(|t| t == ElementTheme::Dark)
    }
    pub fn scope(&self, p: &mut Painter) {
        self.draw_lanes(p, &self.lanes, self.scale)
    }
    pub fn draw_lanes(
        &self,
        p: &mut Painter,
        lanes: &[sweepersim_gui_shared::timeline::Lane],
        (end, span): (f64, f64),
    ) {
        let (w, h) = (p.width(), p.height());
        diagrams::logic(
            &mut scene_canvas::Fluent(p, self.dark()),
            lanes,
            w,
            h,
            end,
            span,
        )
    }
    pub fn wiring(&self, p: &mut Painter) {
        let (w, h) = (p.width(), p.height());
        diagrams::wiring(
            &mut scene_canvas::Fluent(p, self.dark()),
            &self.sim,
            w,
            h,
            self.bus,
        )
    }
    pub fn graphs(&self, p: &mut Painter) {
        let (w, h) = (p.width(), p.height());
        for (i, plot) in self
            .sim
            .plots(self.history, 5 * HZ as u64, w as usize)
            .into_iter()
            .enumerate()
        {
            let y = (i as f64 + 0.5) * h / 4.;
            p.text(
                &format!("{}      ±{:.2}", plot.title, plot.scale),
                Point::new(12., y - h / 8. + 8.),
                13.,
                self.ink(),
            );
            p.line(
                Point::new(8., y),
                Point::new(w - 8., y),
                Color::rgb(149, 155, 168),
                0.5,
            );
            let count = plot.samples.len();
            for (j, col) in [BLUE, GOLD].into_iter().enumerate() {
                let at = |k: usize| {
                    Point::new(
                        12. + k as f64 * (w - 24.) / (count - 1) as f64,
                        y - plot.samples[k][j] / plot.scale * h / 13.,
                    )
                };
                for k in 1..count {
                    p.line(at(k - 1), at(k), col, 1.5);
                }
            }
        }
    }
}
