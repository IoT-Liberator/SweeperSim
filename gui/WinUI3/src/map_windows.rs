// SPDX-License-Identifier: Apache-2.0
//! The window of the robot's map and that of the LiDAR scope.
use super::*;
use crate::input::connect_picker;
use naui_winui3::Microsoft::UI::Xaml::Automation::AutomationProperties;
use naui_winui3::Microsoft::UI::Xaml::ElementTheme;
use naui_winui3::Microsoft::UI::Xaml::UIElement;
use sweepersim_gui_shared::scene_view::SceneView;

pub struct MapWindow {
    win: Window,
    root: Grid,
    canvas: Canvas,
    /// The LiDAR scope, else the map.
    laser: bool,
}

impl MapWindow {
    fn open(ui: &Ui, laser: bool) -> Result<Self> {
        let (name, items, selected): (_, Vec<String>, _) = if laser {
            let ranges = choices::scope_ranges().iter();
            let items = ranges.map(|m| format!("{m} m")).collect();
            (s::map_scope(), items, choices::scope_range_index())
        } else {
            // The scene with the map is the main window's.
            (s::map_window(), choices::map_mode_labels().split_off(1), 0)
        };
        let items: String = items
            .iter()
            .map(|item| format!("<ComboBoxItem Content=\"{item}\"/>"))
            .collect();
        let markup = include_str!("map_window.xaml")
            .replace("%SELECTED%", &selected.to_string())
            .replace("%ITEMS%", &items);
        let root: Grid = XamlReader::Load(&HSTRING::from(markup))?.cast()?;
        for part in ["Choice", "Plot"] {
            let element = get::<UIElement>(&root, part)?;
            AutomationProperties::SetName(&element, &HSTRING::from(&name))?;
        }
        let win = ui
            .window(&s::status_window(&name), 760., 610.)
            .map_err(fail)?;
        let canvas = ui.canvas().map_err(fail)?;
        get::<Grid>(&root, "Plot")?
            .Children()?
            .Append(&canvas.native_grid())?;
        canvas.on_draw(move |p| {
            let _ = access(|s| s.draw_map_window(p, laser));
        });
        connect_picker(&root, "Choice")?;
        win.native_window().SetContent(&root)?;
        set_icon(&win)?;
        win.show();
        Ok(Self {
            win,
            root,
            canvas,
            laser,
        })
    }

    pub(crate) fn set_theme(&self, theme: ElementTheme) -> Result<()> {
        self.root.SetRequestedTheme(theme)
    }

    fn selected(&self) -> Result<usize> {
        Ok(get::<ComboBox>(&self.root, "Choice")?
            .SelectedIndex()?
            .max(0) as usize)
    }
}

impl Screen {
    pub fn open_map_window(&mut self, laser: bool) -> Result<()> {
        let held = &self.map_windows[usize::from(laser)];
        if let Some(window) = held.as_ref().filter(|w| w.win.is_visible()) {
            window.win.show();
            return Ok(());
        }
        let opened = MapWindow::open(&self.ui, laser)?;
        opened.set_theme(crate::remembered::theme(self.kept.appearance))?;
        self.map_windows[usize::from(laser)] = Some(opened);
        self.refresh_map_windows()
    }

    fn draw_map_window(&mut self, p: &mut Painter, laser: bool) -> Result<()> {
        let Some(window) = &self.map_windows[usize::from(laser)] else {
            return Ok(());
        };
        let chosen = window.selected()?;
        let (w, h) = (p.width(), p.height());
        let dark = self.dark();
        let canvas = &mut crate::scene_canvas::Fluent(p, dark);
        if laser {
            let range = choices::scope_ranges()[chosen];
            sweepersim_gui_shared::drawing::laser(canvas, &self.sim, w, h, range);
        } else {
            let view = SceneView {
                map: chosen as u32 + 1,
                rays: false,
                map_summary: false,
                ..SceneView::default()
            };
            sweepersim_gui_shared::drawing::scene(canvas, &self.sim, view, w, h, false);
        }
        Ok(())
    }

    /// The figures under each window's picture, and the scan its map needs.
    pub fn refresh_map_windows(&mut self) -> Result<()> {
        for held in &mut self.map_windows {
            if held.as_ref().is_some_and(|w| !w.win.is_visible()) {
                *held = None;
            }
        }
        for window in self.map_windows.iter().flatten() {
            // The third of the map window's modes is over the ideal scan.
            if !window.laser && window.selected()? == 2 {
                self.sim.request_reference();
            }
            let text = HSTRING::from(self.sim.scope_summary(window.laser));
            let view = get::<TextBlock>(&window.root, "Summary")?;
            if view.Text()? != text {
                view.SetText(&text)?;
            }
        }
        Ok(())
    }

    pub fn map_window_plots(&self) -> Vec<Canvas> {
        let open = self.map_windows.iter().flatten();
        open.map(|w| w.canvas.clone()).collect()
    }

    pub fn close_map_windows(&mut self) {
        for window in self.map_windows.iter_mut().filter_map(Option::take) {
            if window.win.is_visible() {
                window.win.close();
            }
        }
    }
}
