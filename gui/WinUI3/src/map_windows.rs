// SPDX-License-Identifier: Apache-2.0
//! The window of the robot's map and that of the LiDAR scope.
use super::*;
use crate::input::connect_picker;
use naui_winui3::Microsoft::UI::Xaml::Automation::AutomationProperties;
use naui_winui3::Microsoft::UI::Xaml::ElementTheme;
use naui_winui3::Microsoft::UI::Xaml::UIElement;
use sweepersim_gui_shared::scene_view::{SceneView, MAP_OVER_REFERENCE};

pub struct MapWindow {
    win: Window,
    root: Grid,
    canvas: Canvas,
    /// The LiDAR scope, else the map.
    lidar_scope: bool,
}

impl MapWindow {
    fn open(ui: &Ui, lidar_scope: bool) -> Result<Self> {
        let (name, items, selected): (_, Vec<String>, _) = if lidar_scope {
            (
                s::map_scope(),
                choices::lidar_scope_range_labels(),
                choices::lidar_scope_range_index(),
            )
        } else {
            (s::map_window(), choices::map_window_labels(), 0)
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
            let _ = access(|s| s.draw_map_window(p, lidar_scope));
        });
        connect_picker(&root, "Choice")?;
        win.native_window().SetContent(&root)?;
        set_icon(&win)?;
        win.show();
        Ok(Self {
            win,
            root,
            canvas,
            lidar_scope,
        })
    }

    /// Open and not minimised.
    pub(crate) fn shown(&self) -> bool {
        self.win.is_visible() && self.win.state() != naui_core::WindowState::Minimized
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
    pub fn open_map_window(&mut self, lidar_scope: bool) -> Result<()> {
        let held = &self.map_windows[usize::from(lidar_scope)];
        if let Some(window) = held.as_ref().filter(|w| w.win.is_visible()) {
            window.win.show();
            return Ok(());
        }
        let opened = MapWindow::open(&self.ui, lidar_scope)?;
        opened.set_theme(crate::remembered::theme(self.kept.appearance))?;
        self.map_windows[usize::from(lidar_scope)] = Some(opened);
        self.refresh_map_windows()
    }

    fn draw_map_window(&mut self, p: &mut Painter, lidar_scope: bool) -> Result<()> {
        let Some(window) = &self.map_windows[usize::from(lidar_scope)] else {
            return Ok(());
        };
        let chosen = window.selected()?;
        let (w, h) = (p.width(), p.height());
        let dark = self.dark();
        let canvas = &mut crate::scene_canvas::Fluent(p, dark);
        if lidar_scope {
            let range = choices::lidar_scope_ranges()[chosen];
            sweepersim_gui_shared::drawing::lidar_scope(canvas, &self.sim, w, h, range);
        } else {
            let view = SceneView::of_map_window(chosen);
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
            let chosen = SceneView::of_map_window(window.selected()?);
            if !window.lidar_scope && chosen.map == MAP_OVER_REFERENCE {
                self.sim.request_reference();
            }
            let text = HSTRING::from(self.sim.map_window_summary(window.lidar_scope));
            let view = get::<TextBlock>(&window.root, "Summary")?;
            if view.Text()? != text {
                view.SetText(&text)?;
            }
        }
        Ok(())
    }

    pub fn map_window_plots(&self) -> Vec<Canvas> {
        let open = self.map_windows.iter().flatten().filter(|w| w.shown());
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
