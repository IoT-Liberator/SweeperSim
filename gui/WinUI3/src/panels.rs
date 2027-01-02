// SPDX-License-Identifier: Apache-2.0
//! The window's pages and bars as the run and the view have them, and the
//! setting of the elements they are made of.
use super::*;
use crate::window::refresh_now;
use naui_winui3::Microsoft::UI::Dispatching::{DispatcherQueue, DispatcherQueueHandler};
use naui_winui3::Microsoft::UI::Xaml::Automation::AutomationProperties;
use naui_winui3::Microsoft::UI::Xaml::Controls::ContentControl;
use naui_winui3::Microsoft::UI::Xaml::Controls::{
    AppBarButton, Button, ComboBox, CommandBar, Control, ICommandBarElement, MenuFlyout,
    MenuFlyoutItem, NavigationView, Primitives::ToggleButton,
};
use naui_winui3::Microsoft::UI::Xaml::{
    Controls::ToolTipService, DependencyObject, ElementTheme, FocusState, RoutedEventHandler,
    UIElement, Visibility,
};
use sweepersim_gui_shared::layers::Layer;
use sweepersim_gui_shared::parts::{command_title, Parts, RobotCommand};
use windows::Foundation::{IReference, PropertyValue};
pub const VIEWS: [&str; 4] = ["Sim", "Focus", "Model", "Physics"];
/// The places of the views in [`VIEWS`]. The robot's column and its joints stand
/// beside the last two.
pub const SIM: usize = 0;
pub const FOCUS: usize = 1;
pub const MODEL: usize = 2;
pub const PHYSICS: usize = 3;
/// The menu items of the removable parts, in the order of [`sweepersim_gui_shared::parts::Removable::ALL`].
pub const PARTS: [&str; 3] = ["PartBin", "PartCloth", "PartTank"];
/// Below this width or height the dock shows one page at a time.
const COMPACT_WIDTH: f64 = 1110.;
const SHORT_HEIGHT: f64 = 735.;
/// Space runs and pauses, not the menu item. NavigationView focuses the item
/// after it has told the choice, so the focus is asked once the click is over.
pub(crate) fn focus_play_after_the_click() -> Result<()> {
    DispatcherQueue::GetForCurrentThread()?.TryEnqueue(&DispatcherQueueHandler::new(|| {
        access(|s| {
            get::<Control>(&s.root, "Play")?.Focus(FocusState::Programmatic)?;
            Ok(())
        })
    }))?;
    Ok(())
}

/// The text shown while the pointer rests on `element`; none takes it away.
pub(crate) fn tooltip(element: &impl Interface, text: Option<&str>) -> Result<()> {
    let element = element.cast::<DependencyObject>()?;
    match text {
        Some(text) => ToolTipService::SetToolTip(
            &element,
            &PropertyValue::CreateString(&HSTRING::from(text))?,
        ),
        None => ToolTipService::SetToolTip(&element, None::<&IInspectable>),
    }
}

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
        set_text(&self.root, key, text)
    }
    /// The content of a button or of a choice's item.
    pub(crate) fn label(&self, key: &str, text: &str) -> Result<()> {
        let item = get::<ContentControl>(&self.root, key)?;
        item.SetContent(&PropertyValue::CreateString(&HSTRING::from(text))?)
    }
    /// A tooltip on `key`, or none for an empty text.
    pub fn tooltip(&self, key: &str, text: &str) -> Result<()> {
        let target = get::<UIElement>(&self.root, key)?;
        tooltip(&target, Some(text).filter(|text| !text.is_empty()))
    }
    pub fn select_view(&self) -> Result<()> {
        let nav = get::<NavigationView>(&self.root, "Nav")?;
        nav.SetSelectedItem(&get::<IInspectable>(&self.root, VIEWS[self.view])?)
    }
    fn navigation(&mut self) -> Result<()> {
        let nav = get::<NavigationView>(&self.root, "Nav")?;
        // The gear has the name and the key of the button that opens the same.
        if let Ok(gear) = nav.SettingsItem() {
            let title = s::settings_title();
            let key = sweepersim_gui_shared::shortcuts::Command::SessionSettings.label();
            let content = PropertyValue::CreateString(&HSTRING::from(&title))?;
            gear.cast::<ContentControl>()?.SetContent(&content)?;
            AutomationProperties::SetName(&gear.cast::<ContentControl>()?, &HSTRING::from(&title))?;
            tooltip(&gear, Some(&format!("{title} ({key})")))?;
        }
        if let Ok(sel) = nav.SelectedItem() {
            if nav.SettingsItem().is_ok_and(|settings| settings == sel) {
                self.select_view()?;
                self.settings_action("Settings")?;
            }
            for (i, key) in VIEWS.iter().enumerate() {
                if self.view != i && sel == get::<IInspectable>(&self.root, key)? {
                    self.view = i;
                    self.show("Extras", false)?;
                    focus_play_after_the_click()?;
                }
            }
        }
        Ok(())
    }
    /// The 3D Model and Physics pages, which have no dock.
    pub fn beside_column(&self) -> bool {
        matches!(self.view, MODEL | PHYSICS)
    }
    pub fn pick(&self, name: &str) -> Result<usize> {
        selected(&self.root, name)
    }
    /// A checkable menu item for each removable part of the run's robot. The
    /// others leave the menu: collapsed, they would keep its "…" button.
    fn show_removable(&self) -> Result<()> {
        let menu = get::<CommandBar>(&self.root, "Commands")?.SecondaryCommands()?;
        let mut at = 0;
        for (name, item) in PARTS.into_iter().zip(self.sim.removable()) {
            let element = get::<ICommandBarElement>(&self.root, name)?;
            let mut index = 0;
            match (item.is_some(), menu.IndexOf(&element, &mut index)?) {
                (true, false) => menu.InsertAt(at, &element)?,
                (false, true) => menu.RemoveAt(index)?,
                _ => {}
            }
            if let Some(item) = item {
                at += 1;
                self.set_checked(name, item.fitted)?;
                get::<ToggleButton>(&self.root, name)?.SetIsEnabled(item.enabled)?;
            }
        }
        Ok(())
    }

    /// Fill the drop-down of the phone app's commands, and hide it while there
    /// are none.
    fn show_commands(&self, commands: &[RobotCommand]) -> Result<()> {
        let menu = get::<Button>(&self.root, "PhoneCommands")?
            .Flyout()?
            .cast::<MenuFlyout>()?
            .Items()?;
        if menu.Size()? as usize != commands.len() {
            menu.Clear()?;
            for command in commands {
                let item = MenuFlyoutItem::new()?;
                item.SetText(&HSTRING::from(command_title(command)))?;
                let id = command.id;
                item.Click(&RoutedEventHandler::new(move |_, _| {
                    access(|s| {
                        s.sim.command(id);
                        Ok(())
                    })?;
                    refresh_now()
                }))?;
                menu.Append(&item)?;
            }
        }
        self.show("PhoneCommandsSection", !commands.is_empty())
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
    pub fn update_panels(&mut self) -> Result<()> {
        self.navigation()?;
        self.place_detail_drawing()?;
        let parts = self.sim.parts;
        self.show("Focus", parts.motor_controller)?;
        if self.view == FOCUS && !parts.motor_controller {
            self.view = SIM;
            self.select_view()?;
        }
        let map = self.show_page_frame(parts)?;
        self.show("MapMode", parts.robot_map)?;
        self.show("McuDomain", parts.motor_controller)?;
        self.show("DockMcu", parts.mcu_console)?;
        self.show("McuPort", parts.motor_controller)?;
        self.block("McuPort", &self.sim.console_port())?;
        for (i, name) in self.sim.channel_names().iter().enumerate() {
            self.label(&format!("Lane{i}"), name)?;
        }
        self.show("DockAnalyzer", parts.logic_analyzer)?;
        if self.view == FOCUS {
            self.show_processor()?;
        } else {
            self.show_robot_column()?;
        }
        self.show("FocusBar", self.view == FOCUS)?;
        self.show("ModelBar", self.view == MODEL)?;
        self.show("PhysicsBar", self.view == PHYSICS)?;
        self.scroll_lanes(self.view == PHYSICS)?;
        self.arrange(
            self.root.ActualWidth()? < COMPACT_WIDTH,
            self.root.ActualHeight()? < SHORT_HEIGHT,
        )?;
        self.fields()?;
        self.chip_id_look()?;
        self.trace_while_shown(parts)?;

        self.scene_view.map = map;
        self.show_layers()?;
        self.sim.refresh_view(self.scene_view, u64::MAX);
        self.show_speed()?;
        self.show_run_controls(parts)?;
        let seek = get::<Slider>(&self.root, "Seek")?.Value()? / 1000.;
        let sim = &self.sim;
        let tick = self
            .physics_cursor
            .follow(seek, |position| sim.history_tick(position));
        if self.beside_column() {
            self.block("Joints", &self.sim.report(0, tick))?;
        } else {
            self.show_dock()?;
        }
        Ok(())
    }
    /// The view's switches: what they show and whether the run has it.
    fn show_layers(&mut self) -> Result<()> {
        let iso = self.checked("Iso")?;
        if iso != self.scene_view.iso {
            // Either view starts unmoved.
            self.scene_view.pan = (0., 0.);
        }
        self.scene_view.iso = iso;
        self.scene_view.follow = self.checked("Follow")?;
        self.show("Turns", iso)?;
        for layer in Layer::all() {
            let key = layer.key();
            let offer = layer.offer(&self.sim);
            self.show(key, offer.shown)?;
            let switch = get::<ToggleButton>(&self.root, key)?;
            switch.SetIsEnabled(offer.enabled)?;
            // Set anew, a tooltip closes: only when it says something else.
            let told = offer.help.as_deref();
            if self.layer_help.borrow().get(key).map(String::as_str) != told {
                tooltip(&switch, told)?;
                let mut helps = self.layer_help.borrow_mut();
                helps.insert(key, told.unwrap_or_default().to_owned());
            }
            let on = self.checked(key)?;
            layer.set(&mut self.scene_view, on);
        }
        let view = self.scene_view;
        self.show("BrushLegend", view.main_brush || view.side_brush)?;
        self.show("MainLegend", view.main_brush)?;
        self.show("SideLegend", view.side_brush)
    }
    /// A contrast theme of Windows is on.
    pub fn contrast(&self) -> bool {
        use windows::Win32::UI::Accessibility::{HCF_HIGHCONTRASTON, HIGHCONTRASTW};
        use windows::Win32::UI::WindowsAndMessaging::{
            SystemParametersInfoW, SPI_GETHIGHCONTRAST, SYSTEM_PARAMETERS_INFO_UPDATE_FLAGS,
        };
        let size = size_of::<HIGHCONTRASTW>() as u32;
        let mut told = HIGHCONTRASTW {
            cbSize: size,
            ..Default::default()
        };
        // SAFETY: the call writes into a structure of the size it is told.
        let read = unsafe {
            SystemParametersInfoW(
                SPI_GETHIGHCONTRAST,
                size,
                Some(std::ptr::from_mut(&mut told).cast()),
                SYSTEM_PARAMETERS_INFO_UPDATE_FLAGS(0),
            )
        };
        read.is_ok() && told.dwFlags.contains(HCF_HIGHCONTRASTON)
    }
    /// The drawings lie on a dark window: by the app's theme, and under a
    /// contrast theme by the colour it gives windows.
    pub fn dark(&self) -> bool {
        if self.contrast() {
            use windows::Win32::Graphics::Gdi::{GetSysColor, COLOR_WINDOW};
            // SAFETY: reads a colour of the system.
            let [r, g, b, _] = unsafe { GetSysColor(COLOR_WINDOW) }.to_le_bytes();
            return sweepersim_gui_shared::drawing::dark_window([r, g, b]);
        }
        self.root
            .ActualTheme()
            .is_ok_and(|t| t == ElementTheme::Dark)
    }
}

impl Screen {
    /// The preview's brushes rest where Windows' animations are off, from the
    /// start and whenever they are turned off; the reader can turn them on.
    pub(crate) fn follow_motion(&mut self) -> Result<()> {
        use windows::UI::ViewManagement::UISettings;
        let still = !UISettings::new()
            .and_then(|settings| settings.AnimationsEnabled())
            .unwrap_or(true);
        if still && !self.still {
            self.set_checked("MainRoll", false)?;
            self.set_checked("SideRoll", false)?;
        }
        self.still = still;
        Ok(())
    }

    /// The sensor drawing stands in the robot's card, and on MCU Focus where
    /// the scene is small.
    fn place_detail_drawing(&self) -> Result<()> {
        let detail = self.detail.native_grid();
        let twin = get::<Grid>(&self.root, "Twin")?.Children()?;
        let mini = get::<Grid>(&self.root, "Mini")?.Children()?;
        if self.view == FOCUS && mini.Size()? == 0 {
            twin.Clear()?;
            mini.Append(&detail)?
        }
        if self.view != FOCUS && twin.Size()? == 0 {
            mini.Clear()?;
            twin.Append(&detail)?
        }
        Ok(())
    }

    /// Which bars and panels the page in front has; returns the map mode in
    /// effect.
    fn show_page_frame(&mut self, parts: Parts) -> Result<u32> {
        let (sim, focus) = (self.view == SIM, self.view == FOCUS);
        let (model, joints) = (self.view == MODEL, self.beside_column());
        let width = self.root.ActualWidth()?;
        self.show("FloorBar", sim)?;
        self.show("DiagramTitle", focus)?;
        self.show("JointsPanel", joints)?;
        if model {
            self.show_preview_controls()?;
            self.show_model_readout()?;
        }
        self.show("ModelCaption", model)?;
        // The robot's column is the same on every page but MCU Focus.
        self.show("Sidebar", focus || self.checked("SidebarToggle")?)?;
        self.show("RobotPanel", !focus)?;
        self.show("Telemetry", !focus)?;
        self.show("Activity", focus)?;
        self.show("BenchStep", self.sim.config.bench())?;
        let map = parts.map_mode(self.pick("MapMode")? as u32);
        self.show("Overlays", map != 1)?;
        self.place_map_card(sim)?;
        if !sim {
            self.show("Extras", false)?
        }
        self.block("Zoom", &format!("{:.0}%", 100. * self.scene_view.zoom))?;
        let sync = self.sim.sync_line();
        self.show("SyncBadge", width >= 1100. && !sync.is_empty())?;
        self.block("Sync", &sync)?;
        Ok(map)
    }

    /// Record the MCU's transfers only while something shows them: the dock's
    /// analyzer (or its own window) and the MCU Focus counts.
    fn trace_while_shown(&mut self, parts: Parts) -> Result<()> {
        let tabs =
            self.root.ActualWidth()? < COMPACT_WIDTH || self.root.ActualHeight()? < SHORT_HEIGHT;
        let docked =
            parts.logic_analyzer && self.view == SIM && (!tabs || self.pick("DockPage")? == 2);
        self.sim
            .set_tracing(docked || self.view == FOCUS || self.analyzer.is_some());
        Ok(())
    }

    /// The speed list, fixed where the run takes no speed.
    fn show_speed(&mut self) -> Result<()> {
        let controls = self.sim.controls;
        let fixed = sweepersim_gui_shared::fixed_speed(controls);
        let chosen = fixed
            .as_ref()
            .map_or_else(|| self.host.speed(), |fixed| fixed.0);
        if self.pick("Speed")? != chosen {
            get::<ComboBox>(&self.root, "Speed")?.SetSelectedIndex(chosen as i32)?;
        }
        let why = fixed.map_or_else(String::new, |(_, why)| why);
        self.tooltip("SpeedBox", &why)?;
        Ok(())
    }

    /// The keys, the console's input, the phone app's commands and which
    /// buttons the run takes.
    fn show_run_controls(&mut self, parts: Parts) -> Result<()> {
        let controls = self.sim.controls;
        let running = self.sim.running();
        let bench = self.sim.config.bench();
        self.show("Bench", bench && running)?;
        self.show("RobotKeys", !bench)?;
        self.block("KeysTitle", &self.sim.keys_title())?;
        for (name, shown) in ["KeyStart", "KeyDock", "KeySpot"]
            .into_iter()
            .zip(parts.keys)
        {
            self.show(name, shown)?;
        }
        let typing = self.sim.shows_input();
        for name in ["Input", "Send"] {
            self.show(name, typing)?;
        }
        self.show_removable()?;
        self.show_commands(parts.commands)?;
        let name = sweepersim_gui_shared::robot_model::name_of(self.sim.config.robot_value());
        let button = get::<UIElement>(&self.root, "Settings")?;
        let said = format!("{name}, {}", s::settings_title());
        AutomationProperties::SetName(&button, &HSTRING::from(said))?;
        get::<TextBlock>(&self.root, "RobotName")?.SetText(&HSTRING::from(name))?;
        for (name, enabled) in [
            ("Step", controls.step && running),
            ("Input", self.sim.takes_input()),
            ("Send", self.sim.takes_input()),
            ("UntilReply", bench && running),
            ("UntilImu", bench && running),
            ("KeyStart", !bench && self.sim.keys_act()),
            ("KeyDock", !bench && self.sim.keys_act()),
            ("KeySpot", !bench && self.sim.keys_act()),
            ("PhoneCommands", self.sim.keys_act()),
            ("Speed", controls.pace),
            ("Label", self.stage.has_plate()),
        ] {
            get::<naui_winui3::Microsoft::UI::Xaml::Controls::Control>(&self.root, name)?
                .SetIsEnabled(enabled)?;
        }
        get::<AppBarButton>(&self.root, "Stop")?
            .SetIsEnabled(self.host.can_stop(Some(&self.sim)))?;
        self.show_play_button()
    }

    fn show_play_button(&self) -> Result<()> {
        let running = self.sim.running();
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
        Ok(())
    }
}
