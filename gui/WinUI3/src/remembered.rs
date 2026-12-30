// SPDX-License-Identifier: Apache-2.0
//! What is remembered for the person: the appearance and the scenes opened
//! from files, with the command bar's list of them.
use crate::window::refresh_now;
use crate::{access, get, Screen};
use naui_winui3::Microsoft::UI::Xaml::Controls::{
    AppBarButton, ComboBox, MenuFlyout, MenuFlyoutItem, MenuFlyoutSeparator, ToggleMenuFlyoutItem,
};
use naui_winui3::Microsoft::UI::Xaml::{ElementTheme, RoutedEventHandler};
use std::path::PathBuf;
use sweepersim_gui_shared::preferences::{Appearance, Preferences};
use sweepersim_gui_shared::{standing, strings as s};
use windows::Foundation::PropertyValue;
use windows_core::{Interface, Result, HSTRING};

/// The app's own folder for what it keeps.
pub(crate) fn config_folder() -> PathBuf {
    PathBuf::from(std::env::var_os("LOCALAPPDATA").unwrap_or_default()).join("SweeperSim")
}

fn file() -> PathBuf {
    Preferences::file_in(&config_folder())
}

pub(crate) fn theme(appearance: Appearance) -> ElementTheme {
    match appearance {
        Appearance::System => ElementTheme::Default,
        Appearance::Light => ElementTheme::Light,
        Appearance::Dark => ElementTheme::Dark,
    }
}

impl Screen {
    /// Read what is remembered, off the window's thread, and show it.
    pub(crate) fn load_preferences(&mut self) {
        self.off_thread(
            || Preferences::load(&file()),
            |screen, kept| {
                // Nothing chosen leaves what the command line asked for.
                if kept.appearance != Appearance::System {
                    screen.theme_windows(kept.appearance)?;
                }
                let at = Appearance::ALL.iter().position(|&a| a == kept.appearance);
                get::<ComboBox>(&screen.root, "Appearance")?
                    .SetSelectedIndex(at.unwrap_or(0) as i32)?;
                screen.kept = kept;
                screen.loaded_preferences = true;
                screen.scene_opened()
            },
        );
    }

    fn save_preferences(&mut self) {
        let kept = self.kept.clone();
        self.off_thread(
            move || kept.save(&file()),
            |screen, saved| {
                if let Err(why) = saved {
                    screen.host.problem = why;
                }
                Ok(())
            },
        );
    }

    /// Take the appearance chosen on the settings page.
    pub(crate) fn take_appearance(&mut self) -> Result<()> {
        let chosen = Appearance::ALL[self.pick("Appearance")?.min(Appearance::ALL.len() - 1)];
        if self.loaded_preferences && chosen != self.kept.appearance {
            self.kept.appearance = chosen;
            self.theme_windows(chosen)?;
            self.save_preferences();
        }
        Ok(())
    }

    /// Give the main window and those beside it the appearance.
    fn theme_windows(&self, appearance: Appearance) -> Result<()> {
        let theme = theme(appearance);
        self.root.SetRequestedTheme(theme)?;
        for window in self.map_windows.iter().flatten() {
            window.set_theme(theme)?;
        }
        for window in self.analyzer.iter().chain(&self.inspector) {
            window.set_theme(theme)?;
        }
        Ok(())
    }

    /// Note the scene of the session in front and list the scenes anew.
    pub(crate) fn scene_opened(&mut self) -> Result<()> {
        if self.loaded_preferences {
            let before = self.kept.clone();
            let (path, name) = (&self.sim.config.scene, self.sim.scene.name.as_deref());
            self.kept.remember(path, name);
            if self.kept != before {
                self.save_preferences();
            }
        }
        self.list_scenes()
    }

    /// Start a session in `scene` with the other settings as they are.
    pub(crate) fn open_scene_file(&mut self, scene: PathBuf) {
        let mut cfg = self.host.settings.repeat();
        cfg.scene = scene;
        self.replace(cfg);
    }

    /// The flyout of "Open scene": the file chooser, the scenes with the one in
    /// use checked, and taking that one off the list.
    pub(crate) fn list_scenes(&mut self) -> Result<()> {
        let flyout = get::<AppBarButton>(&self.root, "Scenes")?
            .Flyout()?
            .cast::<MenuFlyout>()?;
        let menu = flyout.Items()?;
        menu.Clear()?;
        let browse = MenuFlyoutItem::new()?;
        browse.SetText(&HSTRING::from(s::menu_open_scene()))?;
        let keys = sweepersim_gui_shared::shortcuts::OPEN_SCENE;
        browse.SetKeyboardAcceleratorTextOverride(&HSTRING::from(
            sweepersim_gui_shared::shortcuts::label(keys),
        ))?;
        browse.Click(&RoutedEventHandler::new(|_, _| {
            access(|s| s.click("OpenFile"))?;
            refresh_now()
        }))?;
        menu.Append(&browse)?;
        menu.Append(&MenuFlyoutSeparator::new()?)?;
        let current = self.host.settings.scene.clone();
        let mut removable = false;
        for scene in self.kept.scenes() {
            let item = ToggleMenuFlyoutItem::new()?;
            item.SetText(&HSTRING::from(&scene.title))?;
            item.SetIsChecked(scene.path == current)?;
            removable |= scene.removable && scene.path == current;
            let path = scene.path;
            item.Click(&RoutedEventHandler::new(move |_, _| {
                access(|s| {
                    s.open_scene_file(path.clone());
                    Ok(())
                })?;
                refresh_now()
            }))?;
            menu.Append(&item)?;
        }
        if removable {
            menu.Append(&MenuFlyoutSeparator::new()?)?;
            let forget = MenuFlyoutItem::new()?;
            forget.SetText(&HSTRING::from(s::menu_remove_from_list()))?;
            forget.Click(&RoutedEventHandler::new(|_, _| {
                access(|s| {
                    let current = s.host.settings.scene.clone();
                    s.kept.forget(&current);
                    s.save_preferences();
                    s.list_scenes()
                })
            }))?;
            menu.Append(&forget)?;
        }
        Ok(())
    }

    /// Open the page that shows a recording, in the person's browser.
    pub(crate) fn open_viewer(&mut self) {
        self.off_thread(
            || {
                let page = sweepersim_gui_shared::viewer();
                if !page.is_file() {
                    return Err(s::error_missing_file(&page.display().to_string()));
                }
                std::process::Command::new("explorer")
                    .arg(page)
                    .spawn()
                    .map(drop)
                    .map_err(|e| e.to_string())
            },
            |screen, opened| {
                if let Err(why) = opened {
                    screen.host.problem = why;
                }
                Ok(())
            },
        );
    }

    /// The overlay over the scene while a session starts or one failed to.
    pub(crate) fn show_standing(&self) -> Result<()> {
        let failure = self.host.failure();
        let failure = failure.map(|why| (self.host.lacks_scene(), why));
        let words = standing(self.host.starting(), failure);
        self.show("Standing", self.view == 0 && words.is_some())?;
        let Some(words) = words else { return Ok(()) };
        self.show("Spinner", words.loading)?;
        self.show("StandingWays", !words.loading)?;
        self.block("StandingTitle", &words.title)?;
        self.block("StandingWhy", &words.why)?;
        self.show("StandingWhy", !words.loading)
    }

    /// The text of a button, which its content is.
    pub(crate) fn caption(&self, name: &str, text: &str) -> Result<()> {
        use naui_winui3::Microsoft::UI::Xaml::Controls::Button;
        get::<Button>(&self.root, name)?
            .SetContent(&PropertyValue::CreateString(&HSTRING::from(text))?)
    }
}
